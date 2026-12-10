// Pruebas del extractor de tramas del puerto 8083 (include/fr_ros2/state_frame.h).
//
// datos/estado_8083_crudo.bin: 8 KB capturados del AN5 real (controlador V3.7.34) el 2026-11-12,
// robot quieto: tramas de 385 B, tool_num = 2, sin error ni paro, J1 ≈ -89°.
//
//   colcon build --packages-select fr_ros2
//   colcon test --packages-select fr_ros2 --ctest-args -R test_state_frame
//   colcon test-result --verbose --test-result-base build/fr_ros2
#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "fr_ros2/state_frame.h"

#ifndef FR_TEST_DATOS
#define FR_TEST_DATOS "test/datos"
#endif

namespace {

constexpr size_t TRAMA_AN5 = 385;

std::vector<uint8_t> leer_captura() {
    std::string ruta = std::string(FR_TEST_DATOS) + "/estado_8083_crudo.bin";
    FILE *f = std::fopen(ruta.c_str(), "rb");
    if (f == nullptr) return {};
    std::vector<uint8_t> d(1 << 16);
    size_t n = std::fread(d.data(), 1, d.size(), f);
    std::fclose(f);
    d.resize(n);
    return d;
}

struct Conteo {
    size_t tramas = 0, descartadas = 0, incoherentes = 0, saltos = 0;
    size_t largo = 0;
    FR_nonrt_state ultimo{};
};

// Entrega el flujo en trozos de tamaño aleatorio (como recv() del socket) y revisa cada trama.
Conteo procesar(const std::vector<uint8_t> &s, size_t inicio, unsigned semilla) {
    static uint8_t buf[8192];
    size_t n = 0;
    Conteo c;
    int ult_count = -1;
    std::mt19937 gen(semilla);
    std::uniform_int_distribution<size_t> trozo(1, 700);
    for (size_t p = inicio; p < s.size();) {
        size_t k = std::min(trozo(gen), s.size() - p);
        std::memcpy(buf + n, s.data() + p, k);
        n += k;
        p += k;
        FR_nonrt_state e{};
        auto r = fr_state_frame::extraer(buf, n, &e);
        c.tramas += r.tramas;
        c.descartadas += r.descartadas;
        if (r.hay_trama) {
            c.largo = r.largo_trama;
            if (e.head != 0x5A5A || e.error_code != 0 || e.EMG != 0 || e.tool_num != 2 ||
                e.j1_cur_pos > -88 || e.j1_cur_pos < -90) {
                c.incoherentes++;
            }
            if (ult_count >= 0 && ((ult_count + static_cast<int>(r.tramas)) & 0xFF) != e.count) c.saltos++;
            ult_count = e.count;
            c.ultimo = e;
        }
    }
    return c;
}

// Trama sintética con el formato del controlador: head | count | len | datos | check_sum.
std::vector<uint8_t> trama_sintetica(size_t total, uint8_t count) {
    std::vector<uint8_t> t(total, 0);
    t[0] = 0x5A; t[1] = 0x5A; t[2] = count;
    uint16_t len = static_cast<uint16_t>(total - 7);
    std::memcpy(&t[3], &len, 2);
    uint16_t suma = 0;
    for (size_t k = 0; k < total - 2; k++) suma = static_cast<uint16_t>(suma + t[k]);
    std::memcpy(&t[total - 2], &suma, 2);
    return t;
}

}  // namespace

TEST(StateFrame, CapturaRealCompleta) {
    auto d = leer_captura();
    ASSERT_GT(d.size(), 10 * TRAMA_AN5) << "No se pudo leer " FR_TEST_DATOS "/estado_8083_crudo.bin";
    auto c = procesar(d, 0, 1);
    EXPECT_GE(c.tramas, d.size() / TRAMA_AN5 - 1);
    EXPECT_EQ(c.largo, TRAMA_AN5);
    EXPECT_EQ(c.incoherentes, 0u);
    EXPECT_EQ(c.saltos, 0u);
    EXPECT_EQ(c.ultimo.tool_num, 2);
}

TEST(StateFrame, EmpiezaAMitadDeTrama) {
    auto d = leer_captura();
    ASSERT_FALSE(d.empty());
    auto c = procesar(d, 100, 2);
    EXPECT_GT(c.tramas, 15u);
    EXPECT_LT(c.descartadas, TRAMA_AN5);   // solo la trama cortada del principio
    EXPECT_EQ(c.incoherentes, 0u);
    EXPECT_EQ(c.saltos, 0u);
}

TEST(StateFrame, ByteCorruptoDescartaSoloEsaTrama) {
    auto d = leer_captura();
    ASSERT_FALSE(d.empty());
    auto sano = procesar(d, 0, 3);
    // Primera cabecera de la captura, y un byte dañado en los datos de la quinta trama.
    size_t ini = 0;
    while (ini + 1 < d.size() && !(d[ini] == 0x5A && d[ini + 1] == 0x5A)) ini++;
    d[ini + TRAMA_AN5 * 5 + 50] ^= 0xFF;
    auto c = procesar(d, 0, 3);
    EXPECT_EQ(c.tramas, sano.tramas - 1);  // el check_sum rechaza la dañada
    EXPECT_EQ(c.incoherentes, 0u);
    EXPECT_EQ(c.saltos, 1u);               // falta un count
}

TEST(StateFrame, FirmwareViejoDe357Bytes) {
    // Controladores que envían exactamente sizeof(FR_nonrt_state): también se aceptan.
    std::vector<uint8_t> s;
    for (uint8_t i = 0; i < 4; i++) {
        auto t = trama_sintetica(sizeof(FR_nonrt_state), i);
        s.insert(s.end(), t.begin(), t.end());
    }
    static uint8_t buf[8192];
    size_t n = s.size();
    std::memcpy(buf, s.data(), n);
    FR_nonrt_state e{};
    auto r = fr_state_frame::extraer(buf, n, &e);
    EXPECT_EQ(r.tramas, 4u);
    EXPECT_EQ(r.largo_trama, sizeof(FR_nonrt_state));
    EXPECT_EQ(e.count, 3);
    EXPECT_EQ(n, 0u);
}

TEST(StateFrame, TramaIncompletaQuedaEnElBuffer) {
    auto t = trama_sintetica(TRAMA_AN5, 7);
    static uint8_t buf[8192];
    size_t n = 200;
    std::memcpy(buf, t.data(), n);
    FR_nonrt_state e{};
    auto r = fr_state_frame::extraer(buf, n, &e);
    EXPECT_FALSE(r.hay_trama);
    EXPECT_EQ(n, 200u);                    // espera el resto
    std::memcpy(buf + n, t.data() + 200, TRAMA_AN5 - 200);
    n = TRAMA_AN5;
    r = fr_state_frame::extraer(buf, n, &e);
    EXPECT_TRUE(r.hay_trama);
    EXPECT_EQ(e.count, 7);
    EXPECT_EQ(n, 0u);
}

TEST(StateFrame, LenImposibleNoEsCabecera) {
    // 0x5A5A seguido de un len absurdo (p. ej. dentro de los datos): se salta sin bloquear.
    std::vector<uint8_t> s = {0x5A, 0x5A, 0x00, 0xFF, 0xFF, 1, 2, 3};
    auto t = trama_sintetica(TRAMA_AN5, 9);
    s.insert(s.end(), t.begin(), t.end());
    static uint8_t buf[8192];
    size_t n = s.size();
    std::memcpy(buf, s.data(), n);
    FR_nonrt_state e{};
    auto r = fr_state_frame::extraer(buf, n, &e);
    EXPECT_EQ(r.tramas, 1u);
    EXPECT_EQ(e.count, 9);
    EXPECT_EQ(r.descartadas, 8u);
}
