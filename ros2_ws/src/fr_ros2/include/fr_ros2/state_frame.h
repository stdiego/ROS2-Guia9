#ifndef STATE_FRAME_H
#define STATE_FRAME_H
// Extracción de tramas del puerto 8083 (estado no tiempo real) del controlador Fairino.
//
// Formato de una trama: head 0x5A5A (2 B) | count (1 B) | len (2 B) | datos (len B) | check_sum (2 B)
//   largo total = len + 7;  check_sum = suma de todos los bytes anteriores (16 bits).
//
// Los firmware nuevos agregan campos al final de los datos: un AN5 (FR5 v6) envía 385 B,
// pero FR_nonrt_state mide 357 B. Leer bloques fijos de sizeof(FR_nonrt_state) desfasa el
// flujo y produce valores basura. Aquí se sincroniza con la cabecera, se usa el len de cada
// trama, se verifica el check_sum y se copian solo los campos que conoce el driver.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include "data_type_def.h"

namespace fr_state_frame {

constexpr size_t CABECERA = 5;          // head + count + len
constexpr size_t MAX_TRAMA = 4096;

struct Resultado {
    bool hay_trama = false;   // se obtuvo al menos una trama válida (queda la más reciente)
    size_t tramas = 0;        // tramas válidas extraídas
    size_t descartadas = 0;   // bytes descartados por cabecera o check_sum inválidos
    size_t largo_trama = 0;   // largo total de la última trama válida
};

// Consume tramas completas de buf[0..n). Deja en buf los bytes de una trama incompleta
// (devuelve su cantidad en n). La trama válida más reciente queda en *estado.
inline Resultado extraer(uint8_t *buf, size_t &n, FR_nonrt_state *estado) {
    Resultado r;
    size_t i = 0;
    while (true) {
        while (i + 1 < n && !(buf[i] == 0x5A && buf[i + 1] == 0x5A)) { i++; r.descartadas++; }
        if (i + CABECERA > n) break;                       // falta la cabecera completa
        uint16_t len;
        std::memcpy(&len, buf + i + 3, 2);
        size_t total = static_cast<size_t>(len) + CABECERA + 2;
        if (total < sizeof(FR_nonrt_state) || total > MAX_TRAMA) {  // len imposible: no es cabecera
            i++; r.descartadas++; continue;
        }
        if (i + total > n) break;                          // trama incompleta: esperar más bytes
        uint16_t suma = 0, cs;
        for (size_t k = 0; k < total - 2; k++) suma = static_cast<uint16_t>(suma + buf[i + k]);
        std::memcpy(&cs, buf + i + total - 2, 2);
        if (suma != cs) { i++; r.descartadas++; continue; }
        std::memcpy(estado, buf + i, sizeof(FR_nonrt_state) - 2);   // campos conocidos
        estado->check_sum = cs;
        r.hay_trama = true; r.tramas++; r.largo_trama = total;
        i += total;
    }
    if (i > 0) { std::memmove(buf, buf + i, n - i); n -= i; }
    return r;
}

}  // namespace fr_state_frame
#endif  // STATE_FRAME_H
