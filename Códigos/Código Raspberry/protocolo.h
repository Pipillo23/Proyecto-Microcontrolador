/* ============================================================================
 * protocolo.h  -  TABLA DE TRAMAS I2C   Raspberry Pi (maestro) <-> STM32 (esclavo)
 * ----------------------------------------------------------------------------
 * Este MISMO archivo se usa en la Raspberry Pi y en el STM32. Si cambias un
 * codigo aqui, copia el archivo a los dos proyectos.
 *
 * Protocolo v0x07: reduccion de SPEC-I2C-01 v1.3 a lo que pide "Diseno Interfaz".
 *   v0x07 agrega el lado de giro en las intersecciones (sensor aparte en PB9 del STM32):
 *   comandos CMD_INTER_IZQUIERDA / CMD_INTER_DERECHA y la bandera BAN_INTER_DERECHA en la
 *   trama de estado. Las tramas no cambian de largo (4 y 25 bytes).
 *   v0x06 agrega el control PID del seguidor de linea: comandos para subir/bajar
 *   Kp, Ki y Kd, volver a los valores de fabrica, guardarlos en la flash del STM32 y
 *   activar/desactivar el PID; la trama de estado lleva Kp, Ki y Kd (u16 cada uno) y
 *   las banderas BAN_PID_ACTIVO y BAN_PID_CENTRANDO. Pasa de 19 a 25 bytes.
 *   v0x05 agrega el ajuste de velocidad: comandos CMD_VEL_1..CMD_VEL_9 (9 niveles,
 *   en % de la velocidad base del STM32) y el nivel activo (ST_VEL) en la trama de
 *   estado, que pasa de 18 a 19 bytes.
 *   v0x04 agrega la lectura de los 5 sensores infrarrojos (ST_IR) a la trama de
 *   estado, que pasa de 17 a 18 bytes.
 *   v0x03 agrega la calibracion del sensor de color: estado EST_CALIBRACION,
 *   comandos CMD_CAL_MEDIR / CMD_CAL_REINICIAR, bandera BAN_CAL_MIDIENDO,
 *   colores COLOR_NEGRO / COLOR_BLANCO y el orden de los pasos (cal_color_paso).
 *   (v0x03 tenia 4 bytes de comando y 17 de estado.)
 *   - Trama de COMANDO (Pi -> STM32): largo fijo de 4 bytes.
 *     Cada configuracion posible tiene su propio codigo, por eso no hay payload.
 *   - Trama de ESTADO (STM32 -> Pi): largo fijo de 25 bytes, la Pi la lee
 *     periodicamente (en I2C el esclavo no puede transmitir por iniciativa propia).
 *     Del sensor de color solo viajan el color detectado y los conteos R/G/B;
 *     la lectura cruda y su normalizacion se quedan en el STM32.
 *
 * Reglas heredadas de la SPEC:
 *   - Multibyte en little-endian (byte bajo primero).
 *   - Las tramas se arman y se leen byte a byte (nunca memcpy de un struct).
 *   - CRC-16/CCITT-FALSE: poli 0x1021, inicial 0xFFFF, sin reflexion, sin XOR.
 * ==========================================================================*/
#ifndef PROTOCOLO_H
#define PROTOCOLO_H

#include <stdint.h>

/* --------------------------------------------------------------------------
 * Parametros generales
 * ------------------------------------------------------------------------*/
#define PROTO_VERSION          0x07u   /* viaja en la trama de estado */
#define I2C_DIR_STM32          0x42u   /* direccion de 7 bits del STM32 */

#define T_HEARTBEAT_MS         100u    /* la Pi envia algo al menos cada 100 ms */
#define T_WATCHDOG_STM_MS      500u    /* sin comandos 500 ms en movimiento -> STM32 para */
#define T_PUBLICACION_STM_MS   10u     /* el STM32 refresca la trama de estado */

/* ==========================================================================
 * 1) TRAMA DE COMANDO  (Pi -> STM32), siempre 4 bytes
 *
 *    Byte 0   SEQ    numero de secuencia 1..255 (0 solo en HEARTBEAT)
 *    Byte 1   CMD    codigo de la tabla de abajo
 *    Byte 2   CRC_L  CRC-16 de los bytes 0..1, byte bajo
 *    Byte 3   CRC_H  CRC-16 de los bytes 0..1, byte alto
 * ========================================================================*/
#define CMD_LEN                4u

/* ---- TABLA DE COMANDOS: nombre -> hexadecimal ------------------------- */
#define CMD_HEARTBEAT          0x01u   /* "sigo vivo"; no cambia nada en el STM32   */
#define CMD_START              0x10u   /* iniciar operacion (solo desde IDLE)       */
#define CMD_STOP               0x11u   /* detener; siempre se ejecuta, prioridad maxima */

/* Configuracion de colores: accion asociada a  ROJO / VERDE / AZUL
 * Acciones: FRE = frenar 10 s, RET = retroceder 3 s, VEL = cambio de velocidad.
 * 3 colores y 3 acciones distintas = 3! = 6 combinaciones posibles.       */
#define CMD_COL_FRE_RET_VEL    0x30u   /* R=Frenar      G=Retroceder  B=Velocidad  */
#define CMD_COL_FRE_VEL_RET    0x31u   /* R=Frenar      G=Velocidad   B=Retroceder */
#define CMD_COL_RET_FRE_VEL    0x32u   /* R=Retroceder  G=Frenar      B=Velocidad  */
#define CMD_COL_RET_VEL_FRE    0x33u   /* R=Retroceder  G=Velocidad   B=Frenar     */
#define CMD_COL_VEL_FRE_RET    0x34u   /* R=Velocidad   G=Frenar      B=Retroceder */
#define CMD_COL_VEL_RET_FRE    0x35u   /* R=Velocidad   G=Retroceder  B=Frenar     */
#define CMD_COL_PRIMERO        CMD_COL_FRE_RET_VEL
#define CMD_COL_ULTIMO         CMD_COL_VEL_RET_FRE

/* Configuracion de bifurcaciones                                          */
#define CMD_BIF_SENSADO        0x40u   /* gira hacia el extremo que detecto: S1 izq, S5 der */
#define CMD_BIF_IZQUIERDA      0x41u   /* siempre izquierda */
#define CMD_BIF_DERECHA        0x42u   /* siempre derecha   */
#define CMD_BIF_PRIMERO        CMD_BIF_SENSADO
#define CMD_BIF_ULTIMO         CMD_BIF_DERECHA

/* Lado de giro en las intersecciones (v0x07). Solo en IDLE o EST_CALIBRACION.
 * El lado activo viaja en la bandera BAN_INTER_DERECHA (0 = izquierda).          */
#define CMD_INTER_IZQUIERDA    0x44u   /* en la intersección gira a la izquierda */
#define CMD_INTER_DERECHA      0x45u   /* en la intersección gira a la derecha   */
#define CMD_INTER_PRIMERO      CMD_INTER_IZQUIERDA
#define CMD_INTER_ULTIMO       CMD_INTER_DERECHA

/* Calibracion del sensor de color (v0x03). Solo se aceptan en IDLE o EST_CALIBRACION. */
#define CMD_CAL_MEDIR          0x50u   /* tomar la medicion del paso actual de la calibracion */
#define CMD_CAL_REINICIAR      0x51u   /* empezar la calibracion de nuevo desde NEGRO          */

/* Velocidad (v0x05): 9 niveles. Cada nivel es un % de la velocidad base del STM32
 * (VEL_BASE): nivel 1 = 60 % ... nivel 5 = 100 % ... nivel 9 = 140 %, de 10 en 10.
 * A diferencia del resto de la configuracion, se acepta en CUALQUIER estado (tambien
 * en movimiento) y se aplica de inmediato. Al encender, el STM32 usa VEL_NIVEL_DEFECTO. */
#define CMD_VEL_1              0x61u   /*  60 % */
#define CMD_VEL_2              0x62u   /*  70 % */
#define CMD_VEL_3              0x63u   /*  80 % */
#define CMD_VEL_4              0x64u   /*  90 % */
#define CMD_VEL_5              0x65u   /* 100 % = VEL_BASE */
#define CMD_VEL_6              0x66u   /* 110 % */
#define CMD_VEL_7              0x67u   /* 120 % */
#define CMD_VEL_8              0x68u   /* 130 % */
#define CMD_VEL_9              0x69u   /* 140 % */
#define CMD_VEL_PRIMERO        CMD_VEL_1
#define CMD_VEL_ULTIMO         CMD_VEL_9
#define VEL_NIVELES            9u
#define VEL_NIVEL_DEFECTO      5u      /* 100 % */

/* PID del seguidor de linea (v0x06). Se aceptan en CUALQUIER estado (tambien en
 * movimiento, para ajustar mientras anda) y se aplican de inmediato; solo
 * CMD_PID_GUARDAR exige el carro detenido (grabar la flash frena el programa).
 * Valores (enteros, viajan en ST_KP / ST_KI / ST_KD):
 *   Kp en centesimas  (Kp = 800  -> 8.00)   paso PID_PASO_KP, maximo PID_MAX_KP
 *   Ki en milesimas   (Ki = 10   -> 0.010)  paso PID_PASO_KI, maximo PID_MAX_KI
 *   Kd en centesimas  (Kd = 400  -> 4.00)   paso PID_PASO_KD, maximo PID_MAX_KD
 * Al encender, el STM32 usa los guardados en su flash (o los de fabrica).            */
#define CMD_PID_KP_MAS         0x70u   /* Kp + PID_PASO_KP */
#define CMD_PID_KP_MENOS       0x71u   /* Kp - PID_PASO_KP */
#define CMD_PID_KI_MAS         0x72u   /* Ki + PID_PASO_KI */
#define CMD_PID_KI_MENOS       0x73u   /* Ki - PID_PASO_KI */
#define CMD_PID_KD_MAS         0x74u   /* Kd + PID_PASO_KD */
#define CMD_PID_KD_MENOS       0x75u   /* Kd - PID_PASO_KD */
#define CMD_PID_FABRICA        0x76u   /* volver a los valores de fabrica (no los graba) */
#define CMD_PID_GUARDAR        0x77u   /* grabar Kp, Ki, Kd en la flash (solo detenido) */
#define CMD_PID_ACTIVAR        0x78u   /* seguir la linea con el PID */
#define CMD_PID_DESACTIVAR     0x79u   /* seguir la linea con las correcciones de antes */
#define CMD_PID_PRIMERO        CMD_PID_KP_MAS
#define CMD_PID_ULTIMO         CMD_PID_DESACTIVAR
#define PID_ESCALA_KP          100u
#define PID_ESCALA_KI          1000u
#define PID_ESCALA_KD          100u
#define PID_PASO_KP            50u
#define PID_PASO_KI            2u
#define PID_PASO_KD            50u
#define PID_MAX_KP             5000u
#define PID_MAX_KI             500u
#define PID_MAX_KD             8000u

/* ==========================================================================
 * 2) TRAMA DE ESTADO  (STM32 -> Pi), siempre 25 bytes
 * ========================================================================*/
#define ST_LEN                 25u
#define ST_VERSION             0u   /* u8  = PROTO_VERSION                          */
#define ST_PUB_CNT             1u   /* u8  +1 en cada publicacion (detecta STM32 congelado) */
#define ST_ULT_SEQ             2u   /* u8  SEQ del ultimo comando ejecutado (0 = ninguno) */
#define ST_ULT_RESULTADO       3u   /* u8  resultado de ese comando (RES_*)          */
#define ST_ESTADO              4u   /* u8  EST_*                                     */
#define ST_BANDERAS            5u   /* u8  BAN_*                                     */
#define ST_CFG_COLOR           6u   /* u8  CMD_COL_* activo (0 = sin configurar)     */
#define ST_CFG_BIF             7u   /* u8  CMD_BIF_* activo (0 = sin configurar)     */
#define ST_COLOR               8u   /* u8  color bajo el sensor (COLOR_*)            */
#define ST_CUENTA_R            9u   /* u16 segmentos rojos                           */
#define ST_CUENTA_G            11u  /* u16 segmentos verdes                          */
#define ST_CUENTA_B            13u  /* u16 segmentos azules                          */
#define ST_IR                  15u  /* u8  sensores infrarrojos: bit0 = S1 (izq. extremo) ...
                                       bit4 = S5 (der. extremo); 1 = ese sensor ve la linea */
#define ST_VEL                 16u  /* u8  nivel de velocidad activo, 1..VEL_NIVELES  */
#define ST_KP                  17u  /* u16 Kp del PID en centesimas                  */
#define ST_KI                  19u  /* u16 Ki del PID en milesimas                   */
#define ST_KD                  21u  /* u16 Kd del PID en centesimas                  */
#define ST_CRC                 23u  /* u16 CRC-16 de los bytes 0..22                 */

/* Estados del carro */
#define EST_IDLE               0x00u  /* detenido; unico estado que acepta configuracion */
#define EST_RUN                0x01u  /* siguiendo linea                             */
#define EST_ACT_FRENO          0x02u  /* accion: frenado 10 s, luego vuelve a RUN    */
#define EST_ACT_REVERSA        0x03u  /* accion: retroceso 3 s, luego vuelve a RUN   */
#define EST_BIFURCACION        0x04u  /* resolviendo una bifurcacion                 */
#define EST_FALLA_COM          0x05u  /* detenido por perdida de enlace; requiere STOP */
#define EST_CALIBRACION        0x06u  /* detenido, calibrando el sensor de color; ST_COLOR
                                         dice que color hay que poner bajo el sensor  */

/* Resultados del ultimo comando */
#define RES_OK                 0x00u
#define RES_ERR_DESCONOCIDO    0x03u  /* CMD que no esta en la tabla                 */
#define RES_ERR_ESTADO         0x04u  /* no permitido en el estado actual (p. ej. config en movimiento) */
#define RES_ERR_SIN_CONFIG     0x06u  /* START sin colores o sin bifurcacion configurados */

/* Banderas */
#define BAN_COM_PERDIDA        0x01u  /* el STM32 paro por falta de comandos (se borra con START) */
#define BAN_LINEA_PERDIDA      0x02u  /* la linea no se ve en este momento           */
#define BAN_SENSOR_COLOR_FALLA 0x04u  /* el sensor de color no responde              */
#define BAN_CAL_MIDIENDO       0x08u  /* calibracion: tomando las muestras del paso actual */
#define BAN_PID_ACTIVO         0x10u  /* sigue la linea con el PID                   */
#define BAN_PID_CENTRANDO      0x20u  /* curva: girando en el lugar hasta centrar la linea */
#define BAN_INTER_DERECHA      0x40u  /* intersecciones: gira a la derecha (0 = izquierda) */

/* Colores */
#define COLOR_NINGUNO          0x00u
#define COLOR_ROJO             0x01u
#define COLOR_VERDE            0x02u
#define COLOR_AZUL             0x03u
#define COLOR_NEGRO            0x04u   /* solo como referencia de la calibracion */
#define COLOR_BLANCO           0x05u   /* solo como referencia de la calibracion */
#define COLOR_INDETERMINADO    0xFFu

/* Acciones */
#define ACC_NINGUNA            0x00u
#define ACC_FRENAR             0x01u
#define ACC_RETROCEDER         0x02u
#define ACC_VELOCIDAD          0x03u

/* Estado decodificado (solo para usar en C; NUNCA se copia directo a la trama) */
typedef struct {
    uint8_t  version;
    uint8_t  pub_cnt;
    uint8_t  ult_seq;
    uint8_t  ult_resultado;
    uint8_t  estado;
    uint8_t  banderas;
    uint8_t  cfg_color;
    uint8_t  cfg_bif;
    uint8_t  color;
    uint16_t cuenta_r;
    uint16_t cuenta_g;
    uint16_t cuenta_b;
    uint8_t  ir;        /* bit0 = S1 ... bit4 = S5; 1 = ve la linea */
    uint8_t  vel_nivel; /* 1..VEL_NIVELES */
    uint16_t kp;        /* centesimas */
    uint16_t ki;        /* milesimas  */
    uint16_t kd;        /* centesimas */
} estado_t;

/* Numero de sensores infrarrojos */
#define IR_N                   5u

/* Escala de la normalizacion del sensor de color (la usa solo el STM32):
 * 1000 = el canal vale lo mismo que el canal clear */
#define NORM_ESCALA            1000u

#define DEC_OK                 0
#define DEC_ERR_CRC           -1
#define DEC_ERR_VERSION       -2

/* ==========================================================================
 * 3) FUNCIONES COMUNES (iguales en la Pi y en el STM32)
 * ========================================================================*/
static inline uint16_t crc16(const uint8_t *d, uint16_t n)
{
    uint16_t c = 0xFFFFu;
    while (n--) {
        c ^= (uint16_t)((uint16_t)(*d++) << 8);
        for (uint8_t i = 0; i < 8u; i++)
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
    }
    return c;
}

/* u16 dentro de una trama, little-endian (byte bajo primero) */
static inline void u16_poner(uint8_t *b, uint16_t v)
{
    b[0] = (uint8_t)(v & 0xFFu);
    b[1] = (uint8_t)(v >> 8);
}
static inline uint16_t u16_leer(const uint8_t *b)
{
    return (uint16_t)(b[0] | (b[1] << 8));
}

/* CRC-16 de los primeros n bytes: se guarda en b[n], b[n+1] / se comprueba (1 = coincide) */
static inline void crc_poner(uint8_t *b, uint16_t n)
{
    u16_poner(b + n, crc16(b, n));
}
static inline int crc_ok(const uint8_t *b, uint16_t n)
{
    return u16_leer(b + n) == crc16(b, n);
}

/* Normalizacion por iluminacion: cada canal se divide entre el canal clear.
 *   n = X * 1000 / C      (por mil de C)
 * Asi el resultado depende del COLOR de la superficie y no de cuanta luz
 * llega al sensor (altura, LED, luz ambiente). Con C = 0 devuelve 0.
 * Solo enteros: el STM32F103 no tiene FPU.                                */
static inline uint16_t color_normalizar(uint16_t canal, uint16_t clear)
{
    if (clear == 0u) return 0u;
    uint32_t n = (uint32_t)canal * NORM_ESCALA / clear;
    return (uint16_t)(n > 0xFFFFu ? 0xFFFFu : n);
}

/* Calibracion: pasos en orden (el STM32 pide un color por paso) */
#define CAL_PASOS              5u
static inline uint8_t cal_color_paso(uint8_t paso)
{
    static const uint8_t orden[CAL_PASOS] = {
        COLOR_NEGRO, COLOR_BLANCO, COLOR_AZUL, COLOR_ROJO, COLOR_VERDE
    };
    return (paso < CAL_PASOS) ? orden[paso] : COLOR_NINGUNO;
}

static inline int cmd_es_color(uint8_t c) { return c >= CMD_COL_PRIMERO && c <= CMD_COL_ULTIMO; }
static inline int cmd_es_bif(uint8_t c)   { return c >= CMD_BIF_PRIMERO && c <= CMD_BIF_ULTIMO; }
static inline int cmd_es_inter(uint8_t c) { return c >= CMD_INTER_PRIMERO && c <= CMD_INTER_ULTIMO; }
static inline int cmd_es_vel(uint8_t c)   { return c >= CMD_VEL_PRIMERO && c <= CMD_VEL_ULTIMO; }
static inline int cmd_es_pid(uint8_t c)   { return c >= CMD_PID_PRIMERO && c <= CMD_PID_ULTIMO; }

/* Velocidad: nivel (1..9) <-> codigo de comando, y % de la velocidad base de cada nivel */
static inline uint8_t vel_cmd(uint8_t nivel)      { return (uint8_t)(CMD_VEL_PRIMERO + nivel - 1u); }
static inline uint8_t vel_nivel_de_cmd(uint8_t c) { return (uint8_t)(c - CMD_VEL_PRIMERO + 1u); }
static inline int vel_nivel_valido(uint8_t n)     { return n >= 1u && n <= VEL_NIVELES; }
static inline uint16_t vel_nivel_pct(uint8_t nivel)
{
    return vel_nivel_valido(nivel) ? (uint16_t)(60u + 10u * (nivel - 1u)) : 0u;
}

static inline int estado_en_movimiento(uint8_t e)
{
    return e == EST_RUN || e == EST_ACT_FRENO || e == EST_ACT_REVERSA || e == EST_BIFURCACION;
}

/* Accion asociada a un color (COLOR_ROJO..AZUL) segun el codigo CMD_COL_* activo */
static inline uint8_t color_accion(uint8_t cmd_color, uint8_t color)
{
    static const uint8_t tabla[6][3] = {
        /*  ROJO            VERDE           AZUL          */
        { ACC_FRENAR,     ACC_RETROCEDER, ACC_VELOCIDAD  },  /* 0x30 */
        { ACC_FRENAR,     ACC_VELOCIDAD,  ACC_RETROCEDER },  /* 0x31 */
        { ACC_RETROCEDER, ACC_FRENAR,     ACC_VELOCIDAD  },  /* 0x32 */
        { ACC_RETROCEDER, ACC_VELOCIDAD,  ACC_FRENAR     },  /* 0x33 */
        { ACC_VELOCIDAD,  ACC_FRENAR,     ACC_RETROCEDER },  /* 0x34 */
        { ACC_VELOCIDAD,  ACC_RETROCEDER, ACC_FRENAR     },  /* 0x35 */
    };
    if (!cmd_es_color(cmd_color) || color < COLOR_ROJO || color > COLOR_AZUL)
        return ACC_NINGUNA;
    return tabla[cmd_color - CMD_COL_PRIMERO][color - COLOR_ROJO];
}

/* Inverso: a partir de la accion de cada color devuelve el CMD_COL_* (0 si no existe) */
static inline uint8_t color_cmd_desde_acciones(uint8_t acc_r, uint8_t acc_g, uint8_t acc_b)
{
    for (uint8_t c = CMD_COL_PRIMERO; c <= CMD_COL_ULTIMO; c++)
        if (color_accion(c, COLOR_ROJO) == acc_r && color_accion(c, COLOR_VERDE) == acc_g &&
            color_accion(c, COLOR_AZUL) == acc_b)
            return c;
    return 0;
}

/* Arma una trama de comando de 4 bytes */
static inline void cmd_armar(uint8_t t[CMD_LEN], uint8_t seq, uint8_t cmd)
{
    t[0] = seq;
    t[1] = cmd;
    crc_poner(t, 2);
}

/* Valida una trama de comando recibida. Devuelve 1 si es valida. */
static inline int cmd_leer(const uint8_t *t, uint32_t n, uint8_t *seq, uint8_t *cmd)
{
    if (n != CMD_LEN || !crc_ok(t, 2)) return 0;
    *seq = t[0];
    *cmd = t[1];
    return 1;
}

static inline void estado_codificar(const estado_t *e, uint8_t b[ST_LEN])
{
    b[ST_VERSION]       = PROTO_VERSION;
    b[ST_PUB_CNT]       = e->pub_cnt;
    b[ST_ULT_SEQ]       = e->ult_seq;
    b[ST_ULT_RESULTADO] = e->ult_resultado;
    b[ST_ESTADO]        = e->estado;
    b[ST_BANDERAS]      = e->banderas;
    b[ST_CFG_COLOR]     = e->cfg_color;
    b[ST_CFG_BIF]       = e->cfg_bif;
    b[ST_COLOR]         = e->color;
    u16_poner(b + ST_CUENTA_R, e->cuenta_r);
    u16_poner(b + ST_CUENTA_G, e->cuenta_g);
    u16_poner(b + ST_CUENTA_B, e->cuenta_b);
    b[ST_IR]            = (uint8_t)(e->ir & 0x1Fu);
    b[ST_VEL]           = e->vel_nivel;
    u16_poner(b + ST_KP, e->kp);
    u16_poner(b + ST_KI, e->ki);
    u16_poner(b + ST_KD, e->kd);
    crc_poner(b, ST_CRC);
}

/* Devuelve DEC_OK, DEC_ERR_CRC o DEC_ERR_VERSION */
static inline int estado_decodificar(const uint8_t b[ST_LEN], estado_t *e)
{
    if (!crc_ok(b, ST_CRC))
        return DEC_ERR_CRC;
    if (b[ST_VERSION] != PROTO_VERSION)
        return DEC_ERR_VERSION;
    e->version       = b[ST_VERSION];
    e->pub_cnt       = b[ST_PUB_CNT];
    e->ult_seq       = b[ST_ULT_SEQ];
    e->ult_resultado = b[ST_ULT_RESULTADO];
    e->estado        = b[ST_ESTADO];
    e->banderas      = b[ST_BANDERAS];
    e->cfg_color     = b[ST_CFG_COLOR];
    e->cfg_bif       = b[ST_CFG_BIF];
    e->color         = b[ST_COLOR];
    e->cuenta_r      = u16_leer(b + ST_CUENTA_R);
    e->cuenta_g      = u16_leer(b + ST_CUENTA_G);
    e->cuenta_b      = u16_leer(b + ST_CUENTA_B);
    e->ir            = (uint8_t)(b[ST_IR] & 0x1Fu);
    e->vel_nivel     = b[ST_VEL];
    e->kp            = u16_leer(b + ST_KP);
    e->ki            = u16_leer(b + ST_KI);
    e->kd            = u16_leer(b + ST_KD);
    return DEC_OK;
}

/* ---- Nombres legibles (los usa la Pi; en el STM32 no ocupan memoria si no se llaman) */
static inline const char *cmd_nombre(uint8_t c)
{
    switch (c) {
    case CMD_HEARTBEAT:       return "HEARTBEAT";
    case CMD_START:           return "START";
    case CMD_STOP:            return "STOP";
    case CMD_COL_FRE_RET_VEL: return "COL_FRE_RET_VEL";
    case CMD_COL_FRE_VEL_RET: return "COL_FRE_VEL_RET";
    case CMD_COL_RET_FRE_VEL: return "COL_RET_FRE_VEL";
    case CMD_COL_RET_VEL_FRE: return "COL_RET_VEL_FRE";
    case CMD_COL_VEL_FRE_RET: return "COL_VEL_FRE_RET";
    case CMD_COL_VEL_RET_FRE: return "COL_VEL_RET_FRE";
    case CMD_BIF_SENSADO:     return "BIF_SENSADO";
    case CMD_BIF_IZQUIERDA:   return "BIF_IZQUIERDA";
    case CMD_BIF_DERECHA:     return "BIF_DERECHA";
    case CMD_INTER_IZQUIERDA: return "INTER_IZQUIERDA";
    case CMD_INTER_DERECHA:   return "INTER_DERECHA";
    case CMD_CAL_MEDIR:       return "CAL_MEDIR";
    case CMD_CAL_REINICIAR:   return "CAL_REINICIAR";
    case CMD_VEL_1:           return "VEL_1";
    case CMD_VEL_2:           return "VEL_2";
    case CMD_VEL_3:           return "VEL_3";
    case CMD_VEL_4:           return "VEL_4";
    case CMD_VEL_5:           return "VEL_5";
    case CMD_VEL_6:           return "VEL_6";
    case CMD_VEL_7:           return "VEL_7";
    case CMD_VEL_8:           return "VEL_8";
    case CMD_VEL_9:           return "VEL_9";
    case CMD_PID_KP_MAS:      return "PID_KP_MAS";
    case CMD_PID_KP_MENOS:    return "PID_KP_MENOS";
    case CMD_PID_KI_MAS:      return "PID_KI_MAS";
    case CMD_PID_KI_MENOS:    return "PID_KI_MENOS";
    case CMD_PID_KD_MAS:      return "PID_KD_MAS";
    case CMD_PID_KD_MENOS:    return "PID_KD_MENOS";
    case CMD_PID_FABRICA:     return "PID_FABRICA";
    case CMD_PID_GUARDAR:     return "PID_GUARDAR";
    case CMD_PID_ACTIVAR:     return "PID_ACTIVAR";
    case CMD_PID_DESACTIVAR:  return "PID_DESACTIVAR";
    default:                  return "DESCONOCIDO";
    }
}

static inline const char *estado_nombre(uint8_t e)
{
    switch (e) {
    case EST_IDLE:        return "IDLE";
    case EST_RUN:         return "RUN";
    case EST_ACT_FRENO:   return "FRENANDO 10 s";
    case EST_ACT_REVERSA: return "RETROCEDIENDO 3 s";
    case EST_BIFURCACION: return "BIFURCACION";
    case EST_FALLA_COM:   return "FALLA DE ENLACE";
    case EST_CALIBRACION: return "CALIBRANDO COLOR";
    default:              return "?";
    }
}

static inline const char *resultado_nombre(uint8_t r)
{
    switch (r) {
    case RES_OK:              return "OK";
    case RES_ERR_DESCONOCIDO: return "ERR_DESCONOCIDO";
    case RES_ERR_ESTADO:      return "ERR_ESTADO";
    case RES_ERR_SIN_CONFIG:  return "ERR_SIN_CONFIG";
    default:                  return "?";
    }
}

static inline const char *accion_nombre(uint8_t a)
{
    switch (a) {
    case ACC_FRENAR:     return "Frenar 10 s";
    case ACC_RETROCEDER: return "Retroceder 3 s";
    case ACC_VELOCIDAD:  return "Cambio de velocidad";
    default:             return "-";
    }
}

static inline const char *color_nombre(uint8_t c)
{
    switch (c) {
    case COLOR_NINGUNO:       return "ninguno";
    case COLOR_ROJO:          return "ROJO";
    case COLOR_VERDE:         return "VERDE";
    case COLOR_AZUL:          return "AZUL";
    case COLOR_NEGRO:         return "NEGRO";
    case COLOR_BLANCO:        return "BLANCO";
    case COLOR_INDETERMINADO: return "indeterminado";
    default:                  return "?";
    }
}

/* Lectura de los infrarrojos como texto de 5 caracteres, de S1 (izquierda) a S5 (derecha):
 * '1' = ese sensor ve la linea, '0' = no. Ej.: "00100" = centrado.
 * buf tiene que tener lugar para 6 caracteres (5 + el 0 final). Devuelve buf.          */
static inline char *ir_texto(uint8_t ir, char buf[6])
{
    for (uint8_t i = 0; i < IR_N; i++) buf[i] = (ir & (1u << i)) ? '1' : '0';
    buf[IR_N] = '\0';
    return buf;
}

/* 1 si el sensor S1..S5 (n = 1..5) ve la linea */
static inline int ir_ve_linea(uint8_t ir, uint8_t n)
{
    return (n >= 1u && n <= IR_N) ? ((ir >> (n - 1u)) & 1u) : 0;
}

static inline const char *bif_nombre(uint8_t c)
{
    switch (c) {
    case CMD_BIF_SENSADO:   return "Por sensado (S1 -> izquierda, S5 -> derecha)";
    case CMD_BIF_IZQUIERDA: return "Solo izquierda";
    case CMD_BIF_DERECHA:   return "Solo derecha";
    default:                return "(sin configurar)";
    }
}

static inline const char *inter_nombre(uint8_t c)
{
    switch (c) {
    case CMD_INTER_IZQUIERDA: return "Girar a la izquierda";
    case CMD_INTER_DERECHA:   return "Girar a la derecha";
    default:                  return "(sin configurar)";
    }
}

#endif /* PROTOCOLO_H */
