#include "state_feedback.h"


/******状态信息获取节点******/
/*************************/
state_recv_thread::state_recv_thread(const std::string node_name):rclcpp::Node(node_name,
                   rclcpp::NodeOptions().use_intra_process_comms(true))
{
    using namespace std::chrono_literals;
    _controller_ip = "192.168.58.2";//控制器默认ip地址
    RCLCPP_INFO(rclcpp::get_logger("fairino_hardware"),"Start to create state feedback TCP socket.");
    _next_reconnect_time = std::chrono::steady_clock::now();
    if(!_connect_state_socket()){
        RCLCPP_ERROR(rclcpp::get_logger("fairino_hardware"),"-1002:Can not connect to robot controller, program exit!");
        exit(0);//连接失败，丢出错误并返回
    }
    _state_publisher = this->create_publisher<frhal_msgs::msg::FRState>(
        "nonrt_state_data",
        10
    );
    _locktimer = this->create_wall_timer(100ms,std::bind(&state_recv_thread::_state_recv_callback,this));//创建一个定时器任务用于获取非实时状态数据，触发间隔为100ms
}

state_recv_thread::~state_recv_thread(){
    //关闭并销毁socket
    _close_state_socket();
}

bool state_recv_thread::_connect_state_socket(){
    _socketfd1 = socket(AF_INET,SOCK_STREAM,0);//状态获取端口只有TCP
    if(_socketfd1 == -1){
        RCLCPP_ERROR(rclcpp::get_logger("fairino_hardware"),"-1001:Failed to create state feedback TCP socket");
        return false;
    }
    struct timeval conn_timeout;//限制connect的阻塞时间，避免长时间卡死定时器线程
    conn_timeout.tv_sec = 2;
    conn_timeout.tv_usec = 0;
    setsockopt(_socketfd1,SOL_SOCKET,SO_SNDTIMEO,&conn_timeout,sizeof(conn_timeout));
    struct sockaddr_in tcp_client1;
    tcp_client1.sin_family = AF_INET;
    tcp_client1.sin_port = htons(port1);//8083端口
    tcp_client1.sin_addr.s_addr = inet_addr(_controller_ip.c_str());

    //尝试连接控制器
    int res1 = connect(_socketfd1,(struct sockaddr *)&tcp_client1,sizeof(tcp_client1));
    if(res1){
        _close_state_socket();
        return false;
    }
    RCLCPP_INFO(rclcpp::get_logger("fairino_hardware"),"Connected to robot controller.");
    //将socket设置成非阻塞模式
    int flags1 = fcntl(_socketfd1,F_GETFL,0);
    fcntl(_socketfd1,F_SETFL,flags1|O_NONBLOCK);
    _recv_offset = 0;//新连接从帧边界开始
    return true;
}

void state_recv_thread::_close_state_socket(){
    if(_socketfd1 != -1){
        close(_socketfd1);
        _socketfd1 = -1;
    }
}

void state_recv_thread::_state_recv_callback(){
    //Flujo TCP -> tramas sincronizadas con la cabecera 0x5A5A, largo segun len y check_sum
    //verificado (ver state_frame.h). Antes se leian bloques fijos de sizeof(FR_nonrt_state)
    //y con firmware de trama mas larga (AN5: 385 B frente a 357 B) los datos salian basura.
    static FR_nonrt_state state_data;
    if(_socketfd1 == -1){//连接已断开，按限定频率尝试重连
        if(std::chrono::steady_clock::now() >= _next_reconnect_time){
            _next_reconnect_time = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            if(!_connect_state_socket()){
                RCLCPP_WARN(rclcpp::get_logger("fairino_hardware"),"Reconnect to robot controller state port failed, will retry.");
            }
        }
        if(_socketfd1 == -1){
            return;
        }
    }
    bool got_full_state = false;
    while(true){//读空socket缓冲，只发布最新的完整状态帧，避免数据积压滞后
        int nbytes = recv(_socketfd1,_recv_buff+_recv_offset,sizeof(_recv_buff)-_recv_offset,0);
        if(nbytes > 0){
            _recv_offset += nbytes;
            auto r = fr_state_frame::extraer(_recv_buff,_recv_offset,&state_data);
            if(r.hay_trama){
                got_full_state = true;
                if(r.largo_trama != _largo_trama){
                    _largo_trama = r.largo_trama;
                    RCLCPP_INFO(rclcpp::get_logger("fairino_hardware"),"State frame: %zu bytes (driver uses the first %zu).",
                                _largo_trama,sizeof(FR_nonrt_state)-2);
                }
            }
            if(r.descartadas > 0){
                RCLCPP_WARN(rclcpp::get_logger("fairino_hardware"),"State stream: %zu bytes discarded (bad header or checksum).",r.descartadas);
            }
            if(_recv_offset == sizeof(_recv_buff)){//no deberia ocurrir: buffer lleno sin trama valida
                _recv_offset = 0;
            }
        }else if(nbytes == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)){//对端关闭连接或socket出错(如ECONNRESET)
            RCLCPP_ERROR(rclcpp::get_logger("fairino_hardware"),"-1003: State connection to robot controller lost, will try to reconnect.");
            _close_state_socket();
            _next_reconnect_time = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            break;
        }else{//暂无更多数据(EAGAIN)
            break;
        }
    }
    if(got_full_state){
        //std::cout << "got state data" << std::endl;
        auto msg = frhal_msgs::msg::FRState();
        msg.prg_state = state_data.prg_state;
        msg.error_code = state_data.error_code;
        msg.robot_mode = state_data.robot_mode;
        msg.j1_cur_pos = state_data.j1_cur_pos;
        msg.j2_cur_pos = state_data.j2_cur_pos;
        msg.j3_cur_pos = state_data.j3_cur_pos;
        msg.j4_cur_pos = state_data.j4_cur_pos;
        msg.j5_cur_pos = state_data.j5_cur_pos;
        msg.j6_cur_pos = state_data.j6_cur_pos;
        msg.cart_x_cur_pos = state_data.cart_x_cur_pos;
        msg.cart_y_cur_pos = state_data.cart_y_cur_pos;
        msg.cart_z_cur_pos = state_data.cart_z_cur_pos;
        msg.cart_a_cur_pos = state_data.cart_a_cur_pos;
        msg.cart_b_cur_pos = state_data.cart_b_cur_pos;
        msg.cart_c_cur_pos = state_data.cart_c_cur_pos;
        msg.tool_num = state_data.tool_num;
        msg.j1_cur_tor = state_data.j1_cur_tor;
        msg.j2_cur_tor = state_data.j2_cur_tor;
        msg.j3_cur_tor = state_data.j3_cur_tor;
        msg.j4_cur_tor = state_data.j4_cur_tor;
        msg.j5_cur_tor = state_data.j5_cur_tor;
        msg.j6_cur_tor = state_data.j6_cur_tor;
        msg.prg_name = std::string(state_data.prg_name);
        msg.prg_total_line = state_data.prg_total_line;
        msg.prg_cur_line = state_data.prg_cur_line;
        msg.dgt_output_h = state_data.dgt_output_h;
        msg.dgt_output_l = state_data.dgt_output_l;
        msg.tl_dgt_output_l = state_data.dgt_output_l;
        msg.dgt_input_h = state_data.dgt_input_h;
        msg.dgt_input_l = state_data.dgt_input_l;
        msg.tl_dgt_input_l = state_data.tl_dgt_input_l;
        msg.ft_fx_data = state_data.FT_Fx_data;
        msg.ft_fy_data = state_data.FT_Fy_data;
        msg.ft_fz_data = state_data.FT_Fz_data;
        msg.ft_tx_data = state_data.FT_Tx_data;
        msg.ft_ty_data = state_data.FT_Ty_data;
        msg.ft_tz_data = state_data.FT_Tz_data;
        msg.ft_actstatus = state_data.FT_ActStatus;
        msg.emg = state_data.EMG;
        msg.robot_motion_done = state_data.robot_motion_done;
        msg.grip_motion_done = state_data.grip_motion_done;
        _state_publisher->publish(msg);
    }
}
