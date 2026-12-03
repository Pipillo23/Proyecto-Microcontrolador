// 1 = modo de prueba sin Raspberry Pi: arranca solo al encender, no usa el watchdog
//     y no activa el I2C esclavo de la Pi. El sensor de color funciona igual (I2C por software).
// PONERLO EN 0 PARA LA ENTREGA FINAL.
#define MODO_SIN_PI 0

#include <Arduino.h>
#if !MODO_SIN_PI
#include <Wire_slave.h>          // I2C1 como esclavo de la Pi (núcleo Maple)
#endif
#include <EEPROM.h>              // emulación de EEPROM en flash del núcleo Maple (guarda la calibración)
#include "protocolo.h"           // mismo archivo que usa la Raspberry Pi (va en la carpeta del sketch)
const unsigned long T_ARRANQUE_MS = 3000;   // tiempo para poner el carro en la pista

// --- Definición de Pines (BluePill - STM32F103C8T6) ---
// Core: stm32duino:STM32F1 (maple), subida por ST-Link
// Motores (L298N) - ENA/ENB con jumper (siempre habilitados)
const int IN1 = PA1;   // PWM (TIM2 CH2) - motor izquierdo
const int IN2 = PA2;   // dirección motor izquierdo (LOW adelante / HIGH reversa)
const int IN3 = PA3;   // PWM (TIM2 CH4) - motor derecho
const int IN4 = PA4;   // dirección motor derecho (LOW adelante / HIGH reversa)

// Seguidor de Pista (5 Canales: S1 izq. extremo ... S5 der. extremo)
const int IR_S1 = PB15;
const int IR_S2 = PB14;
const int IR_S3 = PB12;
const int IR_S4 = PB13;
const int IR_S5 = PA10;

// 0 = S5 IGNORADO (no funciona bien): el programa hace como si S5 nunca viera la línea
//     y no le pone interrupción. OJO: sin S5 el carro ve poco la rama derecha de las
//     bifurcaciones; en SENSADO elige siempre la izquierda. Conviene arreglar S5 y poner 1.
// 1 = S5 normal, como antes.
#define USAR_S5 1

// 0 = S1 QUITADO: el programa hace como si S1 nunca viera la línea y no le pone
//     interrupción. Sin S1, en SENSADO la rama izquierda solo se elige por tiempo
//     (T_DECIDIR_BIF_MS) y una línea que se va por la izquierda se ve como perdida.
// 1 = S1 normal.
#define USAR_S1 0

// Nivel que entrega el sensor cuando está SOBRE la línea
const int LINEA = HIGH;

// Sensores "extremos" para SENSADO: S1 a la izquierda, S5 a la derecha.
// Con USAR_S5 0, S5 nunca ve nada: en SENSADO el carro siempre elige la IZQUIERDA.
const uint8_t IR_EXT_IZQ = 0x01;   // S1
const uint8_t IR_EXT_DER = 0x10;   // S5
// Bits del byte "ir" (bit0 = S1 ... bit4 = S5, igual que ST_IR de protocolo.h)
const uint8_t IR_S2_BIT = 0x02, IR_S3_BIT = 0x04, IR_S4_BIT = 0x08;

// Lectura de S5 para TODA la lógica: con USAR_S5 0 siempre "sin línea"
inline int leer_s5() {
#if USAR_S5
  return digitalRead(IR_S5);
#else
  return !LINEA;
#endif
}

// Lectura de S1 para TODA la lógica: con USAR_S1 0 siempre "sin línea"
inline int leer_s1() {
#if USAR_S1
  return digitalRead(IR_S1);
#else
  return !LINEA;
#endif
}

// --- Sensor de INTERSECCIÓN (aparte de la cinta) en PB9 (EXTI9, tolera 5 V) ---
// Cuando se activa (con el carro en RUN):
//   1) avanza recto T_INTER_AVANCE_MS ("INTER_AVANZA" en el log)
//   2) gira hacia lado_inter (lo elige la interfaz) con un motor apagado y el otro a VEL_INTER_GIRO
//      ("INTER_GIRA_IZQ" / "INTER_GIRA_DER"), hasta que S3 deja de ver la línea y la
//      vuelve a encontrar; ahí sigue la línea normal (PID).
//   Si el giro dura más de T_INTER_MAX_GIRO_MS, sigue igual con el seguimiento normal.
//   Para volver a detectar otra intersección, el sensor tiene que desactivarse antes.
// El estado sigue siendo RUN (la Pi y el watchdog lo ven en movimiento, como siempre).
const int IR_INTER = PB9;
const int INTER_ACTIVO = LOW;             // nivel del sensor cuando ve la marca (LOW si es activo en bajo)
const int8_t LADO_INTER = -1;              // al encender: -1 = izquierda, +1 = derecha
                                           // (después lo elige la Pi: CMD_INTER_IZQUIERDA/DERECHA)
volatile int8_t lado_inter = LADO_INTER;   // lado de giro en uso (lo cambia la interfaz)
const unsigned long T_INTER_AVANCE_MS   = 150;    // "un poco" hacia adelante
const unsigned long T_INTER_MAX_GIRO_MS = 3000;   // seguridad: giro máximo
volatile uint8_t       inter_fase    = 0;   // 0 nada, 1 avanzando, 2 girando
volatile unsigned long t_inter       = 0;   // inicio de la fase actual
volatile bool          inter_s3_salio = false;   // girando: S3 ya dejó la línea vieja
volatile bool          inter_armada  = true;     // se puede detectar una intersección nueva
volatile uint8_t       inter_evento  = 0;   // para loop: 1 detectada, 2 gira, 3 S3 la encontró, 4 giro máximo, 5 ignorada
// Tiempo muerto de PB9: después de una activación, se ignoran las siguientes durante este
// tiempo (contado desde la detección). Mientras dura la maniobra ya se ignoran igual.
const unsigned long T_MUERTO_INTER_MS = 2000;
volatile unsigned long t_ult_inter = 0;          // última activación aceptada (0 = ninguna)

// --- Velocidades (PWM en IN1 e IN3, 0 a PWM_MAX) ---
const uint16_t PWM_MAX  = 65535;
const uint16_t VEL_BASE = 18750;      // antes 18750 (x2.4)
const uint16_t VEL_CORR = 0;
// Al corregir (S2/S4) el motor que sigue encendido baja a este porcentaje de la
// velocidad actual (normal, rápida o reversa). 100 = sin bajar, como antes.
const uint8_t  PCT_GIRO = 80;
// Sensores IR que tienen que ver "línea" a la vez para tomarlo como mancha ancha y no como la cinta
const uint8_t  N_MANCHA = 4;
const unsigned long T_RAPIDO_MS = 1000;       // cuánto dura la velocidad rápida (1.5 x, ver vel_rapida())
const uint16_t VEL_REVERSA = 16000;   // antes 14000 (x2.4)
const uint16_t VEL_INTER_GIRO = VEL_BASE;   // motor que sigue encendido al girar en una intersección

// --- Utilidades de números y tiempo (las usan varias partes del programa) ---
static inline int32_t abs32(int32_t v) { return v < 0 ? -v : v; }
static inline int32_t limitar(int32_t v, int32_t minimo, int32_t maximo) {
  return v < minimo ? minimo : (v > maximo ? maximo : v);
}
static inline uint16_t limitar_pwm(uint32_t v) { return (uint16_t)(v > PWM_MAX ? PWM_MAX : v); }
// Varias marcas de tiempo usan 0 como "sin marca": si millis() vale justo 0 se guarda 1
static inline unsigned long marca_tiempo(unsigned long t) { return t ? t : 1; }

// --- Niveles de velocidad (protocolo v0x05): la Pi elige 1..9 = 60 %..140 % de VEL_BASE ---
volatile uint8_t vel_nivel = VEL_NIVEL_DEFECTO;

// ============================================================================
// CONTROL PID DEL SEGUIDOR DE LÍNEA
// ============================================================================
// Error e = dónde está la línea bajo la barra de sensores:
//   S1 = -2000, S2 = -1000, S3 = 0, S4 = +1000, S5 = +2000 (promedio de los que ven línea;
//   p. ej. S3+S4 = +500). Negativo = línea a la izquierda, positivo = a la derecha.
//   Ningún sensor: durante T_HUECO_MS se mantiene el último e (la cinta pasa entre dos
//   sensores); después se toma la línea como perdida hacia el último lado (±E_PERDIDA).
// Corrección u = Kp*e + Ki*suma(e) + Kd*(cambio de e)   [ver escalas en protocolo.h]
//   Avanzando: motor izquierdo = v + u, motor derecho = v - u. Si la línea está en S2 o S4,
//   la rueda interior va en reversa para corregir más rápido (ver INVERTIR_RUEDA_INTERIOR).
//   D se calcula sobre e filtrado y en una ventana de N_DERIV ticks (30 ms): con 5
//   sensores digitales e cambia a saltos, y la derivada de un solo tick sería un pico.
//   I con anti-saturación: tope ±I_MAX, se descarga cuando la línea está centrada y no
//   acumula mientras centra en una curva.
// CURVAS ("no seguir hasta estar centrado"): si |e| >= E_CURVA (la línea llegó a un
//   extremo) o se perdió, el carro deja de avanzar y GIRA EN EL LUGAR hacia la línea
//   (una rueda adelante y la otra atrás, entre VEL_GIRO_MIN y VEL_GIRO_MAX según el PID)
//   hasta que |e| <= E_CENTRADO (solo S3 ve la línea). Recién ahí sigue avanzando.
//   En el log: "PID" avanzando, "PID_CENTRA_IZQ"/"PID_CENTRA_DER" girando en el lugar.
// Kp, Ki y Kd se cambian desde la Pi (CMD_PID_*) y se graban solos en la flash.
// Con el PID desactivado (USAR_PID 0 o CMD_PID_DESACTIVAR) sigue la línea como antes.
// Las bifurcaciones, el cruce del tape y las manchas se manejan igual que antes.
#define USAR_PID 1                             // estado al encender (la Pi lo puede cambiar)
const uint16_t PID_KP_FABRICA = 800;           // 8.00   (centésimas)
const uint16_t PID_KI_FABRICA = 4;             // 0.004  (milésimas)
const uint16_t PID_KD_FABRICA = 400;           // 4.00   (centésimas)
const int32_t  E_PERDIDA   = 2500;             // e cuando se perdió la línea
const int32_t  E_CURVA     = 1500;             // |e| desde el que gira en el lugar
const int32_t  E_CENTRADO  = 250;              // |e| para volver a avanzar (solo S3)
const unsigned long T_HUECO_MS = 80;           // cinta entre dos sensores: mantener e
const int32_t  VEL_GIRO_MIN = 14000;  // antes 14000
const int32_t  VEL_GIRO_MAX = 22000;  // antes 22000
// RUEDA INTERIOR EN REVERSA AL CORREGIR (PID avanzando)
//   Si la línea quedó en S2 o en S4 (|e| >= E_INVERTIR), la rueda del lado hacia el que hay
//   que girar va hacia ATRÁS a VEL_INV_CORR, en vez de solo frenar: el carro corrige más
//   rápido. La otra rueda sigue con v + |u|.
//   Línea a la derecha (S4)  -> rueda DERECHA en reversa  -> gira a la derecha.
//   Línea a la izquierda (S2) -> rueda IZQUIERDA en reversa -> gira a la izquierda.
//   INVERTIR_RUEDA_INTERIOR 0 = como antes (la rueda interior baja hasta 0, sin reversa).
#define INVERTIR_RUEDA_INTERIOR 1
const int32_t  E_INVERTIR   = 1000;            // S2 o S4 solos (S2+S3 o S3+S4 = 500: no invierte)
const int32_t  VEL_INV_CORR = VEL_BASE;           // reversa de la rueda interior (vence la zona muerta)
// SALIDA DE CURVA MÁS LENTA
//   Al terminar de girar en el lugar (PID_CENTRA_IZQ/DER), avanza a PCT_SALIDA_CURVA % de la
//   velocidad durante T_SALIDA_CURVA_MS: endereza en menos distancia y el sensor de color
//   alcanza a leer el segmento que está después de la curva. PCT_SALIDA_CURVA 100 = como antes.
const unsigned long T_SALIDA_CURVA_MS = 250;
const uint8_t  PCT_SALIDA_CURVA  = 60;
const int32_t  I_MAX        = 150000;          // tope de la suma del término I
const uint8_t  N_DERIV      = 6;               // ventana de la derivada (6 x 5 ms = 30 ms)
const int32_t  PESO_IR[IR_N] = { -2000, -1000, 0, 1000, 2000 };   // S1..S5 para el error
volatile bool     pid_activo = USAR_PID;
volatile uint16_t pid_kp = PID_KP_FABRICA, pid_ki = PID_KI_FABRICA, pid_kd = PID_KD_FABRICA;
volatile bool     pid_toca = false;            // ISR_Tick: toca recalcular (una vez cada 5 ms)
volatile bool     pid_centrando = false;       // girando en el lugar en una curva
volatile int32_t  pid_e = 0, pid_u = 0, pid_i = 0, pid_ef = 0;
int32_t           pid_hist[N_DERIV];
uint8_t           pid_hi = 0;
volatile unsigned long pid_t_linea = 0;        // última vez que algún sensor vio la línea
volatile unsigned long t_fin_curva = 0;        // cuándo terminó el último giro en el lugar (0 = nunca)
const char* const ST_PID         = "PID";
const char* const ST_PID_C_IZQ   = "PID_CENTRA_IZQ";
const char* const ST_PID_C_DER   = "PID_CENTRA_DER";
const uint16_t DIR_PID_MAGICO = 0x60;          // flash: Kp, Ki, Kd en 0x61..0x63
const uint16_t PID_MAGICO     = 0x51D0;

// --- Configuración guardada en la flash/EEPROM emulada (se carga sola al encender) ---
// TODA la configuración se graba sola apenas cambia (con el carro detenido) y se vuelve
// a cargar en cada encendido, así que no hay que configurar nada otra vez:
//   - acciones de los colores (cfg_color) y bifurcación (cfg_bif)
//   - nivel de velocidad y PID activo/desactivado
//   - Kp, Ki y Kd (cada +/- de la Pi o del Monitor Serie; "Guardar" ya no hace falta)
//   - calibración del sensor de color (al terminar los 5 pasos)
// Direcciones virtuales: 0x10..0x26 calibración, 0x60 mágico PID + 0x61..0x63 Kp/Ki/Kd,
// 0x70 mágico config + 0x71 colores, 0x72 bifurcación, 0x73 nivel vel, 0x74 PID activo,
// 0x75 lado de la intersección (0 izquierda, 1 derecha).
// Cada valor se valida al cargarlo. Subir el programa con el ST-Link NO borra estas
// páginas mientras el programa ocupe menos de 62 KB (ver FLASH_CAL_PAG0).
const uint16_t DIR_CFG_MAGICO = 0x70;
const uint16_t CFG_MAGICO     = 0xC0F6;

// ¿Quién guarda la configuración (colores, bifurcación, velocidad, PID activo, Kp/Ki/Kd)?
//   0 = la Raspberry (carro_config.txt): el STM32 arranca con los valores de fábrica y la
//       Pi le manda lo guardado al conectarse. El STM32 NO graba ni lee esto de la flash.
//   1 = el STM32 en su flash (como antes).
// La calibración del sensor de color se sigue guardando en la flash del STM32 siempre.
#define GUARDAR_CONFIG_EN_STM32 0

// --- Acciones por color y bifurcación (se temporizan con TIM3 y TIM4, por interrupción) ---
// Cada color (R, G, B) tiene una acción según cfg_color (CMD_COL_* de protocolo.h):
//   FRENAR: detenido T_FRENO_MS y sigue solo.   RETROCEDER: reversa T_REVERSA_MS y sigue.
//   VELOCIDAD: VEL_RAPIDA durante T_RAPIDO_MS y vuelve sola a VEL_BASE.
// MODO_SIN_PI 1: la configuración arranca con los valores de abajo y se cambia por el
// Monitor Serie. MODO_SIN_PI 0: la manda la Pi (hasta entonces START se rechaza).
const unsigned long T_FRENO_MS       = 10000;
const unsigned long T_REVERSA_MS     = 3000;
// BIFURCACIONES (pista con un "rombo": la línea se abre en dos ramas en Y y más adelante
// las dos ramas se vuelven a juntar).
// Bifurcación = DOS grupos de sensores con línea separados por al menos un sensor sin
// línea (p. ej. 01010, 10100, 00101, 10010, 11011): la cinta tapa como mucho 2 sensores
// vecinos, así que dos grupos separados son dos ramas. Funciona aunque el carro entre torcido.
//   T_CONFIRMA_BIF_MS: las dos ramas se tienen que ver al menos este tiempo (filtra ruido).
//   Rama elegida: IZQUIERDA/DERECHA fija, o SENSADO = el lado cuyo sensor extremo ve una
//     rama primero (S1 a la izquierda, S5 a la derecha; sin S5, siempre izquierda). Si
//     ningún extremo ve nada, va recto entre las ramas ("BIF_ESPERA") como mucho
//     T_DECIDIR_BIF_MS y después elige izquierda. Los dos a la vez: izquierda.
//   Siguiendo la rama: solo se mira el grupo de sensores del lado elegido (el de más a la
//     izquierda o el de más a la derecha) y se ignora la otra rama.
//   Fin: cuando se ve una sola rama durante T_UNA_RAMA_MS, o a los T_MAX_BIF_MS.
//   UNIÓN: donde las ramas se vuelven a juntar también se ven dos grupos. Si eso pasa
//     dentro de T_UNION_MS después de una bifurcación, es la unión: sigue el MISMO lado
//     que eligió (que es la rama por la que viene), sin decidir de nuevo. Así no se
//     mete en la otra rama de contramano.
//   T_REARME_BIF_MS: para detectar otra bifurcación hay que ver una sola rama este tiempo.
const unsigned long T_CONFIRMA_BIF_MS = 10;
const unsigned long T_DECIDIR_BIF_MS  = 400;
const unsigned long T_UNA_RAMA_MS     = 250;
const unsigned long T_MAX_BIF_MS      = 1500;
const unsigned long T_REARME_BIF_MS   = 400;
const unsigned long T_UNION_MS        = 5000;
// Después de detectar una bifurcación (o una unión), durante T_BLOQUEO_BIF_MS no se acepta
// otra bifurcación NUEVA: dos grupos de líneas se siguen con el seguimiento normal.
// La UNIÓN de las ramas sí se detecta dentro de ese lapso (para seguir el mismo lado).
const unsigned long T_BLOQUEO_BIF_MS  = 6000;
// PRIORIDAD DE LA BIFURCACIÓN SOBRE EL SEGUIMIENTO
//   Al empezar una Y la cinta se ensancha antes de separarse en dos ramas. Con 3 sensores
//   seguidos (p. ej. 00111) el PID ya giraba fuerte hacia esa rama (e = +1000: rueda interior
//   en reversa) y el carro se metía en ella sin llegar a ver las dos ramas separadas.
//   Con BIF_PRIORIDAD 1, mientras se puede detectar una bifurcación, si se ven 3 o más
//   sensores seguidos con S3 el carro va RECTO ("BIF_POSIBLE") como mucho T_BIF_POSIBLE_MS,
//   esperando que las ramas se separen. Si la cinta vuelve a ser angosta, sigue normal.
//   Además, dentro de una bifurcación la regla de "mancha ancha" ya no manda.
//   BIF_PRIORIDAD 0 = como antes.
#define BIF_PRIORIDAD 1
const unsigned long T_BIF_POSIBLE_MS  = 150;
// NO PASARSE A LA OTRA RAMA
//   Justo después de la Y las dos ramas siguen pegadas: con la rama elegida en S3 la otra
//   todavía se ve en S2 (o S4), p. ej. 01100, y eso es UN solo grupo. La bifurcación se daba
//   por terminada y el PID promediaba S2+S3 (e = -500): giraba hacia la otra rama.
//   Con BIF_SOLO_LADO 1:
//   - Durante la bifurcación nunca corrige hacia el lado contrario al elegido (va recto).
//   - Mientras dura el bloqueo (T_BLOQUEO_BIF_MS desde la detección), el seguimiento normal
//     solo mira la rama del lado elegido: el grupo de más a ese lado y, si pasa por S3, sin
//     sus sensores del otro lado de S3. Una línea que está solo del otro lado sí se corrige.
//   BIF_SOLO_LADO 0 = como antes.
#define BIF_SOLO_LADO 1
const uint8_t CFG_COLOR_PRUEBA = CMD_COL_FRE_RET_VEL;   // R=Frenar G=Retroceder B=Velocidad
const uint8_t CFG_BIF_PRUEBA   = CMD_BIF_SENSADO;       // los mismos que pone la Pi por defecto

// Puente sobre los segmentos de color: los segmentos tienen el ancho de la cinta negra y
// los sensores IR van DELANTE del sensor de color, así que los IR pasan primero sobre el
// color. En el borde del tape, S2 o S4 puede ver algo un instante (el carro empieza a
// corregir) y después ningún sensor ve nada. Para no quedarse girando:
//   - Si ningún sensor ve la línea, S3 la vio hace menos de T_CENTRO_MS y desde entonces
//     ningún extremo (S1/S5) vio nada, es un segmento de color: sigue RECTO, como mucho
//     T_PUENTE_MS. Apenas S2, S3 o S4 ve la línea, la sigue normalmente.
//   - En una curva la línea se va por S1/S5 antes de perderse (o hace rato que S3 no la
//     ve): se mantiene la corrección como siempre, para volver a encontrarla.
// PUENTE_COLOR 0 = desactivado: en curvas cerradas se confundía con el tape y no corregía.
#define PUENTE_COLOR 0
const unsigned long T_PUENTE_MS = 600;
const unsigned long T_CENTRO_MS = 300;
// CRUCE DEL TAPE CON EL SENSOR DE COLOR ADELANTE DE LOS IR
// El sensor de color llega al tape ANTES que los IR. Cuando ve rojo, verde o azul (cada
// medición, aunque el color no se cuente) se "arma" el cruce: mientras los IR todavía ven la
// línea negra, el carro la sigue normal (corrige si hace falta). Cuando los IR llegan al tape
// y ninguno ve línea (00000), el carro va RECTO ("RECTO_TAPE" en el log) hasta que cualquier
// IR vuelva a ver la línea. Así no depende de la velocidad ni de la distancia entre sensores.
//   T_ESPERA_TAPE_MS: si los IR no llegan a 00000 en ese tiempo desde la última vez que el
//     sensor de color vio el color, se desarma (p. ej. el IR ve el tape como línea).
//     Mientras el carro está frenado o retrocediendo, no corre.
//   T_MAX_TAPE_MS: como mucho va recto este tiempo; después busca la línea como siempre.
#define RECTO_EN_TAPE 1
const unsigned long T_ESPERA_TAPE_MS = 1500;
const unsigned long T_MAX_TAPE_MS    = 1000;
volatile uint8_t       tape_fase   = 0;          // 0 nada, 1 armado (color visto), 2 IR sobre el tape
volatile unsigned long t_tape_armado = 0;        // última vez que el sensor de color vio el color
volatile unsigned long t_tape_cruce  = 0;        // cuándo los IR llegaron al tape
volatile bool          tape_cruzado  = false;    // los IR terminaron de cruzar un tape
// Azul (velocidad): la aceleración NO empieza apenas el sensor de color ve el azul, sino
// cuando los IR terminaron de cruzar el tape (tape_cruzado), o a los
// T_MAX_ESPERA_RAPIDO_MS por las dudas.
const unsigned long T_MAX_ESPERA_RAPIDO_MS  = 2000;
volatile bool    rapido_pendiente = false;      // azul visto: acelerar al terminar de cruzar el tape
volatile unsigned long t_rapido_pendiente = 0;
volatile bool    inicio_rapido = false;         // lo levanta ISR_Tick; loop lo avisa por serial
volatile unsigned long t_ult_color_visto = 0;   // última medición clasificada como R, G o B
// Búsqueda de la línea:
//   - S1 o S5 solos también corrigen (la línea quedó muy a un lado, p. ej. al salir de un tape).
//   - Si ningún sensor ve la línea por más de T_BUSQUEDA_MS, gira hacia el lado donde la vio
//     por última vez (ultimo_lado). Si la perdió yendo centrado, sigue recto.
const unsigned long T_BUSQUEDA_MS = 400;
volatile int8_t  ultimo_lado = 0;               // -1 la vio a la izquierda, +1 a la derecha, 0 centro
volatile unsigned long t_sin_linea = 0;         // desde cuándo ningún sensor ve la línea (0 = la ve)
// 1 = el Monitor muestra cada cambio de los motores con lo que ven los 5 IR (para depurar)
#define LOG_MOTORES 1

// RETROCESO SIGUIENDO LA LÍNEA (verde = retroceder T_REVERSA_MS).
// Sin memoria del camino: retrocede mirando los IR, con la lógica de corrección INVERTIDA.
// Avanzando, si la línea está a la derecha acelera la rueda IZQUIERDA (izq = v + u,
// der = v - u). En reversa los sensores van atrás del eje, así que para llevarlos hacia la
// línea hay que acelerar la reversa de la rueda del MISMO lado de la línea:
//   izq = -(v - u), der = -(v + u)     (v = VEL_REVERSA, u = KP_REVERSA * e)
//   Línea a la derecha (S4/S5) -> rueda DERECHA más rápido hacia atrás ("REV_LINEA_DER").
//   Línea a la izquierda (S1/S2) -> rueda IZQUIERDA más rápido hacia atrás ("REV_LINEA_IZQ").
// Si ningún IR ve la línea (p. ej. sobre un tape) mantiene la última corrección.
//   SEGUIR_EN_REVERSA 1 = sigue la línea en reversa.
//   SEGUIR_EN_REVERSA 0 = retroceso recto a VEL_REVERSA.
// Si en reversa se tuerce de más, bajar KP_REVERSA; si no alcanza a corregir, subirlo.
#define SEGUIR_EN_REVERSA 1
const uint16_t KP_REVERSA = 600;               // 6.00 (centésimas, misma escala que Kp)
volatile int32_t rev_e = 0;                    // último error visto en reversa
const char* const ST_REV_RECTO = "REV_RECTO";
const char* const ST_REV_IZQ   = "REV_LINEA_IZQ";
const char* const ST_REV_DER   = "REV_LINEA_DER";

// Temporizadores de un disparo: TIM3 = fin de la acción, TIM4 = fin de la bifurcación.
// TIM2 sigue dedicado al PWM. Reloj de 72 MHz / 36000 = 2 kHz (0.5 ms), máximo 32 s.
#define TIM_ACCION TIMER3
#define TIM_BIF    TIMER4
const uint16_t TEMP_PRESCALER = 35999;
const uint32_t TEMP_TICKS_MS  = 2;

// I2C1 por hardware, ESCLAVO 0x42 hacia la Raspberry Pi (pines fijos del periférico):
//   PB6 = SCL -> GPIO3 (pin 5) de la Pi      PB7 = SDA -> GPIO2 (pin 3) de la Pi      GND común
const int SCL_RASP = PB6;
const int SDA_RASP = PB7;

// I2C POR SOFTWARE hacia el TCS34725 (los mismos pines PB10/PB11 que usaba el I2C2).
// No se usa el periférico I2C2 ni Wire1: su driver se quedaba esperando para siempre si el
// sensor se desconectaba a mitad de una lectura, y se trababa todo el programa (también la
// comunicación con la Pi). Acá cada espera tiene tiempo límite: si el sensor no responde o
// deja una línea en bajo, la función devuelve error y el programa sigue.
// Los pines funcionan como open-drain: HIGH = soltar la línea (la suben las pull-ups del
// módulo del sensor), LOW = llevarla a 0.
const int SCL_COLOR = PB10;
const int SDA_COLOR = PB11;
const unsigned int  I2C_SW_MEDIO_US   = 4;      // medio período de SCL (~80-100 kHz)
const unsigned long I2C_SW_TIMEOUT_US = 1000;   // espera máxima a que SCL suba

// USB: si al encender no hay una compu (powerbank o cargador de pared), se apaga el USB.
// Esos cargadores suelen unir D+ y D-, y el USB del STM32 queda generando interrupciones
// sin parar, que no dejan trabajar al I2C del sensor de color. Con la compu el USB queda
// como siempre (aunque el Monitor Serie se abra después). Para usar el Monitor Serie hay
// que conectar la compu ANTES de encender (o reiniciar la placa con la compu conectada).
// Cómo se sabe si hay compu: cuando una compu reconoce la placa, le asigna una dirección
// USB, que queda en el registro DADDR del USB (bits 0..6). Un cargador o una powerbank
// nunca la asignan. Se espera hasta T_ESPERA_USB_MS (Windows tarda ~1 s después del reset).
const unsigned long T_ESPERA_USB_MS = 3000;
#define USB_DADDR (*(volatile uint32_t *)0x40005C4Cu)   // registro DADDR del USB del STM32F103
// 1 = detecta la compu y, si no hay, apaga el USB (para la powerbank).
// 0 = el USB queda SIEMPRE encendido (para probar el Monitor Serie si la detección falla).
#define DETECTAR_COMPU 0
// Al encender (tarda hasta 3 s sin compu), el LED dice qué se decidió: 3 parpadeos cortos = compu detectada (USB
// encendido); 1 parpadeo largo = sin compu (USB apagado).
bool hay_compu = false;

// Todos los mensajes pasan por Consola: sin compu no se toca el Serial (con el USB apagado,
// Serial.print podría quedarse esperando para siempre). Junta los caracteres y los envía
// por línea, para no mandar un paquete USB por cada letra.
class ConsolaSegura : public Print {
public:
  size_t write(uint8_t c) {
    if (!hay_compu) return 1;
    buf[n++] = c;
    if (c == '\n' || n >= sizeof(buf)) enviar();
    return 1;
  }
  int available() { return hay_compu ? Serial.available() : 0; }
  int read()      { return hay_compu ? Serial.read() : -1; }
private:
  uint8_t buf[64];
  uint8_t n = 0;
  void enviar() { if (n) { Serial.write((const uint8 *)buf, (uint32)n); n = 0; } }
};
ConsolaSegura Consola;

// LED de la placa (activo en bajo): encendido mientras corre setup(). Si se queda
// encendido, el programa se trabó en la inicialización.
const int LED_PLACA = PC13;

// --- Sensor de color ---
// Integración de 24 ms (antes 50 ms). Un segmento de 5 cm a 0.5 m/s pasa bajo el
// sensor en 100 ms: caben ~4 mediciones y el color se confirma con 2 seguidas.
// Máximo de cuenta con 24 ms: (256 - 0xF6) * 1024 = 10240.
//
// El sensor se maneja con escrituras/lecturas I2C directas, SIN la librería de Adafruit
// y SIN la Wire del núcleo Maple: las transferencias las hace el I2C por software de abajo
// (i2c_sw_*), que tiene tiempo límite en todas sus esperas.
#define TCS34725_ADDRESS               0x29
#define TCS34725_COMMAND_BIT           0x80
#define TCS34725_AUTOINCREMENTO        0x20
#define TCS34725_LIMPIAR_INT           0xE6   // comando especial: borra la interrupción (AINT)
#define TCS34725_ENABLE                0x00
#define TCS34725_ENABLE_PON            0x01   // encendido del oscilador interno
#define TCS34725_ENABLE_AEN            0x02   // mediciones RGBC
#define TCS34725_ENABLE_AIEN           0x10   // interrupción en el pin INT
#define TCS34725_ATIME                 0x01
#define TCS34725_PERS                  0x0C
#define TCS34725_PERS_NONE             0x00   // interrupción en cada fin de medición
#define TCS34725_CONTROL               0x0F
#define TCS34725_GAIN_4X               0x01
#define TCS34725_ID                    0x12   // 0x44 (TCS34721/5) o 0x4D (TCS34723/7)
#define TCS34725_STATUS                0x13
#define TCS34725_STATUS_AINT           0x10
#define TCS34725_CDATAL                0x14
#define TCS34725_INTEGRATIONTIME_24MS  0xF6
#define COLOR_T_INTEGRACION TCS34725_INTEGRATIONTIME_24MS
const uint32_t CUENTA_MAX_COLOR = (256u - (uint8_t)COLOR_T_INTEGRACION) * 1024u;

// Cómo se entera el STM32 de que hay una medición nueva:
//   1 = POR INTERRUPCIÓN: el pin INT del TCS34725 baja al terminar cada medición
//       (registro PERS = 0 + AIEN). Cablear INT -> PA8 (y GND común). La ISR solo levanta
//       una bandera; la lectura I2C se hace en loop. Además, como respaldo, cada
//       T_TICK_MS se consulta el registro STATUS igual que sin INT: si el cable INT
//       falla, los colores se siguen leyendo (antes el respaldo era cada 100 ms y con
//       eso no alcanzaba a confirmar ningún color). En el Monitor, "INT: n" cuenta los
//       flancos que llegan: si se queda en 0, el INT no está llegando a PA8.
//   0 = POR TIEMPO: sin cable INT. La interrupción de TIM1 (cada T_TICK_MS)
//       levanta una bandera y loop consulta el bit AINT del registro STATUS; si hay
//       medición nueva, la lee. Así no se lee dos veces la misma medición.
// TIM1 corre SIEMPRE como base de tiempo de 5 ms (ISR_Tick): además del sondeo del color,
// termina la velocidad rápida y el puente, porque no queda otro temporizador libre.
#define COLOR_POR_INTERRUPCION 1
const int COLOR_INT = PA8;       // INT del TCS34725 (solo con COLOR_POR_INTERRUPCION 1): open-drain,
                                 // activo en bajo. EXTI8 no choca con los IR (EXTI 10, 12, 13, 14 y 15)
volatile uint16_t n_int_color = 0;               // flancos del INT recibidos (diagnóstico)
const unsigned long T_TICK_MS           = 5;     // período de TIM1 (base de tiempo)
#define TIM_TICK TIMER1                          // TIM1 (TIM2 PWM, TIM3 acciones, TIM4 bifurcación)
volatile bool color_listo = false;               // la levanta ISR_Color
volatile bool color_consultar = false;           // la levanta ISR_Tick (TIM1)
bool tcs_ok = false;
bool color_falla = false;                        // 5 lecturas I2C fallidas seguidas
uint8_t fallas_color = 0;
uint16_t col_r = 0, col_g = 0, col_b = 0, col_c = 0;   // última lectura cruda
unsigned long t_ult_consulta_color = 0;
// Recuperación del sensor: si deja de entregar mediciones, loop lo vuelve a configurar
const unsigned long T_SIN_DATO_COLOR_MS  = 300;  // sin medición nueva por este tiempo -> reiniciar
const unsigned long T_REINTENTO_COLOR_MS = 500;  // entre intentos de reconexión
unsigned long t_ult_dato_color     = 0;          // última medición leída
unsigned long t_ult_reintento_color = 0;
uint16_t      n_reinicios_color    = 0;          // veces que hubo que reiniciar el sensor

// LED de la placa como indicador cuando no hay Monitor Serie (con la powerbank):
//   parpadeo lento (1 por s)   = todo bien, el sensor de color está midiendo
//   encendido 0.3 s seguidos   = se contó un segmento de color
//   fijo, sin parpadear        = el programa se trabó (loop detenido)
//   GRUPOS de parpadeos cortos y una pausa de 1.5 s = el sensor no mide. La cantidad
//   de parpadeos de cada grupo dice por qué (causa_color):
//     1 = SCL/SDA sin pull-up: el módulo del sensor no tiene alimentación o un cable está suelto
//     2 = hay pull-ups pero el sensor no contesta por I2C (dirección, SDA/SCL cruzados, sensor reiniciándose)
//     3 = contesta, pero no entrega mediciones nuevas o las lecturas fallan
const uint8_t CAUSA_NINGUNA = 0, CAUSA_SIN_PULLUPS = 1, CAUSA_NO_RESPONDE = 2, CAUSA_SIN_MEDICIONES = 3;
uint8_t causa_color = CAUSA_NINGUNA;             // se borra recién cuando llega una medición
const unsigned long T_LED_COLOR_MS = 300;
unsigned long t_led_color = 0;                   // momento en que se contó el último color

// --- Calibración del sensor de color (se hace una vez y queda guardada en la flash) ---
// Al encender, el STM32 busca la calibración guardada en la flash. Si la encuentra (y es
// válida) la usa y no pide nada. Si no hay ninguna, arranca en EST_CALIBRACION y pide,
// en orden, NEGRO, BLANCO, AZUL, ROJO y VERDE (cal_color_paso() en protocolo.h). En cada
// paso promedia N_MUESTRAS_CAL mediciones y las guarda como referencia. Al terminar los
// 5 pasos, la calibración se graba en la flash y sirve para los próximos encendidos.
// Para cambiarla: conectar el STM32 a la compu por USB, abrir el Monitor Serie (115200)
// y enviar 'c'. Después 'm' en cada paso. Si se desconecta antes de terminar los 5
// pasos, la calibración anterior sigue guardada y se vuelve a cargar al encender.
// Quién indica cuándo medir: 'm' por el Monitor Serie (en los dos modos); con
// MODO_SIN_PI 0 también la interfaz de la Pi (CMD_CAL_MEDIR, CMD_CAL_REINICIAR).
// Después, cada medición se clasifica como el color de referencia más parecido.
const uint8_t  N_MUESTRAS_CAL     = 8;    // ~200 ms con 24 ms de integración
const uint8_t  N_CONFIRMA         = 3;    // mediciones seguidas iguales para aceptar un color
const uint16_t MARGEN_AMBIGUO_PCT = 150;  // la 2ª referencia debe estar >= 1.5 veces más lejos
const uint16_t N_MAX              = 2000; // tope de los valores normalizados (por mil de C)
const uint16_t BRILLO_MAX         = 4000; // tope del brillo relativo al blanco (por mil)
uint8_t  cal_paso      = 0;               // 0..CAL_PASOS-1
uint8_t  cal_restantes = 0;               // > 0: tomando las muestras del paso actual
uint32_t cal_suma[4]   = {0, 0, 0, 0};    // C crudo y r, g, b normalizados
uint16_t ref_c[CAL_PASOS];                // C promedio de cada color de referencia
uint16_t ref_n[CAL_PASOS][3];             // r, g, b normalizados (por mil de C)
bool     cal_completa  = false;
bool     cal_valida    = false;           // hay referencias (cargadas o recién calibradas)
unsigned long t_fin_cal = 0;
uint8_t color_candidato = COLOR_NINGUNO, n_iguales = 0;
uint8_t ultimo_contado  = COLOR_NINGUNO; // evita contar dos veces el mismo segmento

// --- Calibración guardada en la flash (librería EEPROM del núcleo Maple) ---
// Usa las 2 últimas páginas de 1 KB de los 64 KB de la C8T6 (0x0800F800 y 0x0800FC00).
// El programa debe ocupar menos de 62 KB (el IDE muestra el tamaño al compilar).
// Volver a subir el programa NO borra la calibración, salvo que crezca hasta esas páginas.
// Cada dato es un uint16 con una "dirección virtual"; se guarda también un número mágico,
// la versión del formato y una suma de verificación: si algo no coincide, se recalibra.
const uint32_t FLASH_CAL_PAG0  = 0x0800F800;
const uint32_t FLASH_CAL_PAG1  = 0x0800FC00;
const uint32_t FLASH_CAL_TAM   = 0x400;                    // página de 1 KB
const uint16_t CAL_MAGICO      = 0xCA1B;
const uint16_t CAL_VERSION     = 0x0100 | CAL_PASOS;       // si cambia el formato, cambiarla
const uint16_t DIR_CAL_MAGICO  = 0x10;
const uint16_t DIR_CAL_VERSION = 0x11;
const uint16_t DIR_CAL_DATOS   = 0x12;                     // ref_c[0..4] y luego ref_n[0..4][0..2]
const uint16_t N_DATOS_CAL     = CAL_PASOS * 4;
const uint16_t DIR_CAL_SUMA    = DIR_CAL_DATOS + N_DATOS_CAL;
bool flash_ok = false;                                     // EEPROM.init() funcionó

// --- Estado del carro según protocolo.h (lo maneja loop) ---
volatile uint8_t estado = EST_IDLE;             // EST_*; lo lee también ISR_Linea
uint8_t  banderas_fijas = 0;                    // BAN_COM_PERDIDA (se borra con START)
#if MODO_SIN_PI
bool     arranco   = false;                     // ya hizo el arranque automático
uint8_t  cfg_color = CFG_COLOR_PRUEBA;          // modo de prueba: ya configurado
uint8_t  cfg_bif   = CFG_BIF_PRUEBA;
#else
uint8_t  cfg_color = 0;                         // CMD_COL_* activo (0 = sin configurar)
uint8_t  cfg_bif   = 0;                         // CMD_BIF_* activo (0 = sin configurar)
#endif

// --- Acciones y bifurcación (las usan ISR_Linea y las ISR de los temporizadores) ---
volatile uint16_t vel_avance = VEL_BASE;        // velocidad normal (según el nivel) o rápida
volatile int8_t  lado_bif = 0;                  // rama elegida: -1 izq., +1 der., 0 SENSADO sin decidir
volatile bool    bif_armada = true;             // se puede detectar una bifurcación nueva
volatile unsigned long t_dos_ramas = 0;         // desde cuándo se ven dos ramas (0 = no se ven)
volatile unsigned long t_una_rama  = 0;         // desde cuándo se ve una sola rama o ninguna (0 = se ven dos)
volatile unsigned long t_bif       = 0;         // cuándo se detectó la bifurcación
volatile unsigned long t_bloqueo_bif = 0;       // última detección, para T_BLOQUEO_BIF_MS (0 = sin bloqueo)
volatile unsigned long t_bif_posible = 0;       // desde cuándo la cinta se ve ancha (0 = no)
volatile bool    bif_es_union  = false;         // la detección actual es la unión de las ramas
volatile bool    union_pendiente = false;       // hubo una bifurcación: la próxima es la unión
volatile unsigned long t_fin_bif = 0;           // cuándo terminó la última bifurcación
volatile int8_t  lado_ult_bif = 0;              // lado que se eligió en la última bifurcación
volatile int8_t  lado_post_bif = 0;             // lado a respetar durante el bloqueo (0 = ninguno)
volatile uint8_t bif_evento = 0;                // para loop: 1 detectada, 2 lado decidido, 3 terminó, 4 unión
volatile uint8_t bif_ir = 0;                    // IR al detectarla (para el aviso)
volatile bool    fin_reversa = false;           // lo levanta ISR_FinAccion; lo atiende loop
volatile uint16_t ticks_rapido = 0;             // > 0: velocidad rápida; ISR_Tick la descuenta
volatile bool    fin_rapido = false;            // lo levanta ISR_Tick; loop lo avisa por serial
volatile bool    puente = false;                // cruzando un segmento de color sin ver la línea
volatile unsigned long t_puente = 0;
volatile unsigned long t_ult_s3 = 0;            // última vez que S3 vio la línea
volatile bool    ext_desde_centro = false;      // S1 o S5 vieron línea después de S3
uint8_t ignorar_segmentos = 0;                  // segmentos que se vuelven a pasar tras retroceder

// --- Un color por vuelta ---
// Un color ya hecho no se vuelve a ejecutar hasta que en la vuelta se hayan hecho los 3
// (rojo, verde y azul, en cualquier orden); entonces empieza una vuelta nueva.
// CONTAR_REPETIDOS false: el color repetido tampoco se cuenta (se toma como lectura falsa).
// CONTAR_REPETIDOS true : se cuenta, pero no se ejecuta su acción.
const bool CONTAR_REPETIDOS = false;
uint8_t colores_vuelta = 0;                     // bit 0 = ROJO, bit 1 = VERDE, bit 2 = AZUL
const uint8_t TODOS_LOS_COLORES = 0x07;
uint8_t  color_actual = COLOR_NINGUNO;          // COLOR_* bajo el sensor
uint16_t count_red = 0;
uint16_t count_green = 0;
uint16_t count_blue = 0;
uint8_t  ult_seq = 0;                           // SEQ del último comando ejecutado
uint8_t  ult_resultado = RES_OK;
uint8_t  pub_cnt = 0;

// --- Recepción I2C: la llena la ISR de I2C, la vacía loop ---
const uint8_t COLA_LEN = 8;
volatile uint8_t cola_seq[COLA_LEN], cola_cmd[COLA_LEN];
volatile uint8_t cola_ini = 0, cola_fin = 0;
volatile unsigned long t_ult_trama = 0;         // última trama válida (incluye HEARTBEAT)

// --- Trama de estado lista para enviar (la arma loop, la envía la ISR de I2C) ---
uint8_t trama_estado[ST_LEN];
unsigned long t_ult_publicacion = 0;

unsigned long last_serial_print = 0;

// Estado actual de las salidas (lo escribe el ISR, lo imprime loop)
volatile int32_t vel_izq = 0, vel_der = 0;   // + adelante, - reversa (int32: VEL_RAPIDA no cabe en int16)
volatile const char* motor_state = "DETENIDO";

// Prototipos
void ISR_Linea();
void ISR_Interseccion();
void terminar_interseccion(uint8_t ev);
void girar_hacia(int8_t lado, uint16_t vg, const char* st_izq, const char* st_der);
void ISR_Color();
void ISR_Tick();
void temporizador_periodico(timer_dev *t, uint32_t ms, voidFuncPtr isr);
void temporizador_preparar(timer_dev *t, uint32_t cr1, uint16_t recarga, voidFuncPtr isr);
uint16_t temp_recarga(uint32_t ms);
void atender_sensor_color();
bool tcs_conectar();
bool color_sin_datos();
const __FlashStringHelper* causa_nombre(uint8_t c);
void actualizar_led();
void i2c_sw_iniciar();
bool i2c_sw_escribir(uint8_t dir, const uint8_t *datos, uint8_t n);
bool i2c_sw_leer(uint8_t dir, uint8_t cmd, uint8_t *buf, uint8_t n);
bool tcs_leer(uint8_t reg, uint8_t *buf, uint8_t n);
bool tcs_escribir(uint8_t reg, uint8_t valor);
bool tcs_limpiar_interrupcion();
bool tcs_iniciar();
void registrar_falla_color();
uint8_t clasificar_color(uint16_t c, uint16_t r, uint16_t g, uint16_t b);
void procesar_color();
void segmento_nuevo(uint8_t c);
void aviso_segmento(uint8_t c);
void iniciar_accion(uint8_t acc);
void reanudar();
void ISR_FinAccion();
void ISR_FinBifurcacion();
int8_t elegir_lado_bif(uint8_t ir);
void terminar_bifurcacion();
uint8_t contar_ramas(uint8_t ir);
uint8_t rama_del_lado(uint8_t ir, int8_t lado);
uint8_t ir_del_lado(uint8_t ir, int8_t lado);
void imprimir_config();
void temporizador_config(timer_dev *t, voidFuncPtr isr);
void temporizador_iniciar(timer_dev *t, uint32_t ms);
void temporizador_parar(timer_dev *t);
void cal_iniciar();
void empezar_calibracion(const __FlashStringHelper* sin_sensor);
void imprimir_rgb(uint16_t r, uint16_t g, uint16_t b);
void imprimir_referencia(uint8_t k);
bool cal_pedir_medicion();
void cal_muestra();
void cal_avisar_paso();
uint16_t* cal_dato(uint16_t i);
uint16_t cal_suma_verif();
bool flash_leer(uint16_t dir, uint16_t *v);
bool flash_escribir(uint16_t dir, uint16_t valor);
bool cal_guardar();
bool cal_cargar();
void cal_imprimir_referencias();
#if !MODO_SIN_PI
void i2c_recibir(int cantidad);
void i2c_responder();
#endif
bool bus_con_pullups(int pin_scl, int pin_sda);
void ejecutar_comando(uint8_t seq, uint8_t cmd);
void publicar_estado();
void arrancar();
void detener(uint8_t nuevo_estado);
void cancelar_acciones();
bool detenido_o_calibrando();
bool linea_perdida();
uint8_t ir_bits();
uint8_t contar_bits(uint8_t ir);
int32_t error_linea(uint8_t ir);
void pid_seguir(uint8_t ir);
void pid_calcular(uint8_t ir, bool reiniciar);
void pid_reiniciar(int32_t e);
bool pid_curva_terminada(int32_t e, bool hay_linea);
void pid_terminar_curva(int32_t e);
void reversa_seguir();
uint8_t pid_comando(uint8_t cmd);
bool pid_cargar();
void pid_imprimir();
void imprimir_fijo(uint16_t v, uint16_t escala);
bool cfg_guardar();
bool cfg_cargar();
uint16_t vel_normal();
uint16_t vel_rapida();
void aplicar_nivel_vel();
void stop_motors();
void set_motors(int32_t izq, int32_t der, const char* state);
void drive_motor(int pin_pwm, int pin_dir, int32_t v);

void setup() {
  // Puerto serie USB: solo para depurar con la PC (la Pi se comunica únicamente por I2C).
  // Sin "while (!Serial);": con el carro en batería no hay USB y el programa se quedaría ahí.
  Serial.begin(115200);

  pinMode(LED_PLACA, OUTPUT);
  digitalWrite(LED_PLACA, LOW);    // LED encendido: inicializando

  // Motores: IN1 e IN3 con PWM (TIM2 CH2 y CH4), IN2 e IN4 como dirección
  pinMode(IN1, PWM);
  pinMode(IN3, PWM);
  pinMode(IN2, OUTPUT);
  pinMode(IN4, OUTPUT);
  digitalWrite(IN2, LOW);
  digitalWrite(IN4, LOW);

  stop_motors();

  // Configuración de Pines de Sensores IR (Entrada)
  // Con pull-up interno: si el módulo seguidor está sin alimentar (solo USB, sin batería)
  // los pines no quedan al aire. Al aire, el ruido dispara las interrupciones CHANGE sin
  // parar y el USB deja de atenderse. Con el módulo alimentado, su salida manda sobre el pull-up.
  pinMode(IR_S1, INPUT_PULLDOWN);
  pinMode(IR_S2, INPUT_PULLDOWN);
  pinMode(IR_S3, INPUT_PULLDOWN);
  pinMode(IR_S4, INPUT_PULLDOWN);
  pinMode(IR_S5, INPUT_PULLDOWN);
  // Intersección: la resistencia interna lleva el pin al nivel "inactivo" si el sensor no está
  pinMode(IR_INTER, INTER_ACTIVO == HIGH ? INPUT_PULLDOWN : INPUT_PULLUP);

  // ¿Hay una compu en el USB? (los motores ya están detenidos mientras se espera)
  unsigned long t_usb = millis();
  while ((USB_DADDR & 0x7Fu) == 0 && millis() - t_usb < T_ESPERA_USB_MS) { }
  hay_compu = (USB_DADDR & 0x7Fu) != 0;   // la compu le asignó una dirección a la placa
#if !DETECTAR_COMPU
  hay_compu = true;                      // USB siempre encendido
#endif
  // Aviso con el LED (activo en bajo): 3 cortos = compu, 1 largo = sin compu
  digitalWrite(LED_PLACA, HIGH); delay(300);
  if (hay_compu) {
    for (uint8_t i = 0; i < 3; i++) { digitalWrite(LED_PLACA, LOW); delay(120); digitalWrite(LED_PLACA, HIGH); delay(120); }
  } else {
    digitalWrite(LED_PLACA, LOW); delay(800); digitalWrite(LED_PLACA, HIGH);
  }
  delay(300);
  digitalWrite(LED_PLACA, LOW);          // vuelve a encendido: sigue el setup()
  if (hay_compu) {
    Consola.println(F("[INFO] Compu detectada por USB: Monitor Serie activo."));
  } else {
    // Sin compu: se apagan las interrupciones del USB (no se llama a Serial.end())
    nvic_irq_disable(NVIC_USB_LP_CAN_RX0);
    nvic_irq_disable(NVIC_USB_HP_CAN_TX);
  }

  // Sensor de color TCS34725 por I2C por software (PB10 = SCL, PB11 = SDA)
  // Si no responde al encender (por ejemplo, la powerbank tarda en dar tensión estable),
  // loop lo vuelve a intentar cada T_REINTENTO_COLOR_MS (ver atender_sensor_color).
  tcs_ok = tcs_conectar();         // ID, 24 ms, ganancia 4x, INT en cada medición
  t_ult_dato_color = millis();
  if (tcs_ok) Consola.println(F("[INFO] Sensor TCS34725 detectado correctamente."));
  else        Consola.println(F("[ERROR] No se encontró el sensor TCS34725: se reintenta cada 0.5 s. Revise las conexiones I2C."));
#if COLOR_POR_INTERRUPCION
  pinMode(COLOR_INT, INPUT_PULLUP);                // INT es open-drain: necesita pull-up
  attachInterrupt(COLOR_INT, ISR_Color, FALLING);
  Consola.println(F("[INFO] Color por interrupción (INT del TCS34725 en PA8) y sondeo de respaldo cada 5 ms."));
#else
  Consola.print(F("[INFO] Color por tiempo: TIM1 consulta el sensor cada "));
  Consola.print(T_TICK_MS); Consola.println(F(" ms."));
#endif
  temporizador_periodico(TIM_TICK, T_TICK_MS, ISR_Tick);   // base de tiempo de 5 ms
  // Memoria flash para la calibración (emulación de EEPROM en las 2 últimas páginas)
  EEPROM.PageBase0 = FLASH_CAL_PAG0;
  EEPROM.PageBase1 = FLASH_CAL_PAG1;
  EEPROM.PageSize  = FLASH_CAL_TAM;
  flash_ok = (EEPROM.init() == EEPROM_OK);
  if (!flash_ok) Consola.println(F("[FLASH] ERROR: no se pudo iniciar la EEPROM emulada: la configuración NO se guardará."));

  // Calibración del color: se carga la guardada (aunque el sensor todavía no haya
  // respondido: se usará cuando se recupere). Si no hay, se calibra y se guarda al final.
#if !GUARDAR_CONFIG_EN_STM32
  Consola.println(F("[CONFIG] La configuración la guarda la Raspberry: se aplica cuando se conecte."));
#endif
  if (pid_cargar()) Consola.print(F("[PID] Valores cargados de la flash: "));
  else              Consola.print(F("[PID] Valores de fábrica: "));
  pid_imprimir();

  // Configuración (colores, bifurcación, velocidad, PID activo): la última guardada
  if (cfg_cargar()) Consola.print(F("[CONFIG] Cargada de la flash: "));
  else              Consola.print(F("[CONFIG] No hay configuración guardada: "));
  imprimir_config();
  vel_avance = vel_normal();                     // con el nivel de velocidad cargado

  if (cal_cargar()) {
    cal_valida = true;
    cal_completa = true;
    t_fin_cal = millis();
    estado = EST_IDLE;
    Consola.println(F("[CAL] Calibración cargada de la flash:"));
    cal_imprimir_referencias();
    Consola.println(F("[CAL] Para calibrar de nuevo envíe 'c'; para borrarla, 'b' (Monitor Serie)."));
  } else if (tcs_ok) {
    if (flash_ok) Consola.println(F("[CAL] No hay calibración guardada: hay que calibrar."));
    else          Consola.println(F("[CAL] ERROR: no se pudo iniciar la flash; la calibración no se guardará."));
    cal_iniciar();
  } else {
    cal_completa = true;
    t_fin_cal = millis();
    Consola.println(F("[AVISO] Sin sensor y sin calibración guardada: no se detectarán colores."));
  }

#if MODO_SIN_PI
  // Modo de prueba: el I2C esclavo de la Pi no se activa
  Consola.println(F("[AVISO] MODO_SIN_PI: I2C de la Raspberry Pi deshabilitado."));
#else
  // I2C1 como esclavo en 0x42. La trama de estado queda armada ANTES de habilitar el
  // esclavo, para que la primera lectura de la Pi ya reciba una trama válida.
  publicar_estado();
  t_ult_trama = millis();
  Wire.onReceive(i2c_recibir);     // la Pi escribe una trama de comando (4 bytes)
  Wire.onRequest(i2c_responder);   // la Pi lee la trama de estado (ST_LEN = 25 bytes)
  // Solo con pull-ups en PB6/PB7 (Pi conectada o resistencias de 4.7k a 3.3 V).
  // Si la Pi se conecta después de encender, hay que reiniciar la Blue Pill.
  if (bus_con_pullups(SCL_RASP, SDA_RASP)) {
    Wire.begin(I2C_DIR_STM32);
    Consola.println(F("[INFO] Bus I2C de la Pi detectado: esclavo 0x42 activo."));
  } else {
    Consola.println(F("[AVISO] Sin pull-ups en PB6/PB7 (Pi desconectada): I2C esclavo deshabilitado."));
  }
#endif

  // Temporizadores de un disparo para las acciones (freno/retroceso) y la bifurcación
  temporizador_config(TIM_ACCION, ISR_FinAccion);
  temporizador_config(TIM_BIF,    ISR_FinBifurcacion);
#if MODO_SIN_PI
  imprimir_config();
#endif

  // --- Interrupciones externas por cambio en los pines del seguidor ---
  // Cada sensor usa su propia línea EXTI (15, 14, 12, 13 y 10), así que no chocan.
  // S5 solo si USAR_S5 es 1.
  // CHANGE: entra tanto cuando un sensor ve la línea como cuando la deja de ver.
  // Timer2 queda dedicado al PWM de los motores.
#if USAR_S1
  attachInterrupt(IR_S1, ISR_Linea, CHANGE);   // con USAR_S1 0 no: el pin queda sin sensor
#endif
  attachInterrupt(IR_S2, ISR_Linea, CHANGE);
  attachInterrupt(IR_S3, ISR_Linea, CHANGE);
  attachInterrupt(IR_S4, ISR_Linea, CHANGE);
#if USAR_S5
  attachInterrupt(IR_S5, ISR_Linea, CHANGE);   // con USAR_S5 0 no: si falla, no genera interrupciones falsas
#endif
  attachInterrupt(IR_INTER, ISR_Interseccion, CHANGE);   // EXTI9: no choca con los IR ni con PA8

  digitalWrite(LED_PLACA, HIGH);   // LED apagado: setup() terminó
  Consola.println(F("[INFO] Sistema inicializado."));
}

void loop() {
  #if MODO_SIN_PI
  // Arranque automático, una sola vez, T_ARRANQUE_MS después de terminar (o cargar) la calibración
  if (!arranco && cal_completa && estado == EST_IDLE && millis() - t_fin_cal >= T_ARRANQUE_MS) {
    arranco = true;
    arrancar();
  }
#endif
  // Monitor Serie (USB, 115200). En los dos modos:
  //   'c' vuelve a calibrar desde NEGRO (detiene el carro). La nueva se guarda en la
  //       flash al terminar los 5 pasos; si se apaga antes, sigue la anterior.
  //   'm' toma la medición del paso de calibración
  //   'b' BORRA la calibración guardada y empieza a calibrar (si se apaga sin terminar,
  //       al encender pedirá calibrar otra vez)
  //   'v' muestra la calibración en uso
  //   PID: 'k' muestra Kp/Ki/Kd; 'Q'/'A' Kp +/-; 'W'/'Z' Ki +/-; 'E'/'D' Kd +/-;
  //        'K' valores de fábrica; 'g' guardar en la flash; 'P' activar/desactivar el PID
  // Solo con MODO_SIN_PI 1:
  //   's' arranca, 'x' detiene
  //   '1'..'6' acciones de los colores (CMD_COL_FRE_RET_VEL ... CMD_COL_VEL_RET_FRE)
  //   'i' bifurcación a la izquierda, 'd' a la derecha, 'n' por sensado (solo detenido)
  //   '<' intersección a la izquierda, '>' a la derecha (solo detenido)
  //   'R', 'G', 'B' simulan pasar sobre un segmento de ese color (prueba sin pista)
  //   'p' muestra la configuración
  if (Consola.available()) {
    char c = Consola.read();
    if (c == 'm') {
      if (!cal_pedir_medicion())
        Consola.println(F("[CAL] No se puede medir ahora (no está calibrando o ya está midiendo)."));
    }
    else if (c == 'c') empezar_calibracion(F("[CAL] Sin sensor de color: no se puede calibrar."));
    else if (c == 'b') {
      // Borra la calibración guardada (anula el número mágico) y empieza a calibrar
      if (!flash_ok || !flash_escribir(DIR_CAL_MAGICO, 0))
        Consola.println(F("[CAL] ERROR: no se pudo borrar la calibración de la flash."));
      else {
        Consola.println(F("[CAL] Calibración guardada BORRADA."));
        empezar_calibracion(F("[CAL] Sin sensor de color: no se puede calibrar ahora."));
      }
    }
    else if (c == 'k') pid_imprimir();
    else if (c == 'Q' || c == 'A' || c == 'W' || c == 'Z' || c == 'E' || c == 'D' ||
             c == 'K' || c == 'g' || c == 'P') {
      // PID desde el Monitor Serie (lo mismo que los botones de la Pi)
      uint8_t cmd = (c == 'Q') ? CMD_PID_KP_MAS : (c == 'A') ? CMD_PID_KP_MENOS :
                    (c == 'W') ? CMD_PID_KI_MAS : (c == 'Z') ? CMD_PID_KI_MENOS :
                    (c == 'E') ? CMD_PID_KD_MAS : (c == 'D') ? CMD_PID_KD_MENOS :
                    (c == 'K') ? CMD_PID_FABRICA : (c == 'g') ? CMD_PID_GUARDAR :
                    (pid_activo ? CMD_PID_DESACTIVAR : CMD_PID_ACTIVAR);
      if (pid_comando(cmd) != RES_OK) Consola.println(F("[PID] Con el carro en movimiento no se guarda en la flash."));
    }
    else if (c == 'v') {
      if (estado == EST_CALIBRACION) cal_avisar_paso();
      else if (!tcs_ok) Consola.println(F("[CAL] Sin sensor de color."));
      else { Consola.println(F("[CAL] Calibración en uso:")); cal_imprimir_referencias(); }
    }
#if MODO_SIN_PI
    else {
    bool detenido = detenido_o_calibrando();
    if (c == 's' && estado == EST_IDLE) { arranco = true; arrancar(); }   // ya no hace falta el arranque automático
    else if (c == 'x' && estado != EST_CALIBRACION) detener(EST_IDLE);
    else if ((c >= '1' && c <= '6') || c == 'i' || c == 'd' || c == 'n' || c == '<' || c == '>') {
      if (!detenido) Consola.println(F("[CONFIG] ERROR: solo se puede configurar con el carro detenido ('x')."));
      else {
        if (c >= '1' && c <= '6') cfg_color = (uint8_t)(CMD_COL_PRIMERO + (c - '1'));
        else if (c == '<' || c == '>') lado_inter = (c == '>') ? +1 : -1;
        else cfg_bif = (c == 'i') ? CMD_BIF_IZQUIERDA : (c == 'd') ? CMD_BIF_DERECHA : CMD_BIF_SENSADO;
        cfg_guardar();
        c = 'p';
      }
    }
    else if (c == 'R' || c == 'G' || c == 'B') {
      Consola.print(F("[PRUEBA] Segmento simulado: ")); Consola.println(c);
      segmento_nuevo(c == 'R' ? COLOR_ROJO : c == 'G' ? COLOR_VERDE : COLOR_AZUL);
    }
    if (c == 'p') imprimir_config();
    }
#endif
  }

  // Terminó un retroceso. Si el carro quedó dentro de un segmento, al avanzar ya no
  // "entra" a él, así que hay uno menos que ignorar (ver segmento_nuevo)
  if (fin_reversa) {
    fin_reversa = false;
    if (ultimo_contado != COLOR_NINGUNO && ignorar_segmentos) ignorar_segmentos--;
  }

#if LOG_MOTORES
  // Cada cambio de los motores, con lo que ven los IR en ese momento (S1..S5, 1 = línea)
  {
    static const char* st_ant = 0;
    const char* st_ahora = (const char*)motor_state;
    if (st_ahora != st_ant) {
      st_ant = st_ahora;
      Consola.print(F("[MOTOR] ")); Consola.print(millis()); Consola.print(F(" ms -> "));
      Consola.print(st_ahora);
      char t_ir[IR_N + 1];
      Consola.print(F(" | IR ")); Consola.print(ir_texto(ir_bits(), t_ir));
      Consola.print(F(" | color: ")); Consola.println(color_nombre(color_actual));
    }
  }
#endif
  if (inicio_rapido) {
    inicio_rapido = false;
    Consola.print(F("[ACCION] Empieza la velocidad RAPIDA por ")); Consola.print(T_RAPIDO_MS);
    Consola.println(F(" ms"));
  }
  if (bif_evento) {
    noInterrupts();
    uint8_t ev = bif_evento; bif_evento = 0;
    int8_t lado = lado_bif; uint8_t irb = bif_ir;
    interrupts();
    if (ev == 3) {
      Consola.println(F("[BIF] Terminó: sigue la línea normal"));
    } else {
      if (ev == 1 || ev == 4) {
        Consola.print(ev == 4 ? F("[BIF] UNIÓN de ramas, IR S1..S5 = ") : F("[BIF] Bifurcación, IR S1..S5 = "));
        for (uint8_t i = 0; i < 5; i++) Consola.print((irb >> i) & 1u);
        Consola.print(F(" -> "));
      } else {
        Consola.print(F("[BIF] Lado decidido -> "));
      }
      Consola.println(lado < 0 ? F("rama IZQUIERDA") : lado > 0 ? F("rama DERECHA")
                                : F("SENSADO: recto hasta que un extremo vea una rama"));
    }
  }
  if (fin_rapido) {
    fin_rapido = false;
    Consola.println(F("[ACCION] Fin de la velocidad rápida: vuelve a NORMAL"));
  }
  if (inter_evento) {
    noInterrupts();
    uint8_t ev = inter_evento; inter_evento = 0;
    interrupts();
    if (ev == 1)      Consola.println(F("[INTER] Intersección detectada: avanza un poco"));
    else if (ev == 2) Consola.println(lado_inter < 0 ? F("[INTER] Gira a la IZQUIERDA (motor izquierdo apagado)")
                                                     : F("[INTER] Gira a la DERECHA (motor derecho apagado)"));
    else if (ev == 3) Consola.println(F("[INTER] S3 encontró la línea: sigue normal"));
    else if (ev == 4) Consola.println(F("[INTER] Giro demasiado largo sin encontrar la línea: sigue normal"));
    else              Consola.println(F("[INTER] Activación ignorada: dentro del tiempo muerto"));
  }

  // 1) Ejecutar los comandos que llegaron por I2C, en orden
  while (cola_ini != cola_fin) {
    uint8_t seq = cola_seq[cola_ini];
    uint8_t cmd = cola_cmd[cola_ini];
    cola_ini = (uint8_t)((cola_ini + 1) % COLA_LEN);
    ejecutar_comando(seq, cmd);
  }

  // 2) Watchdog de enlace: en movimiento y sin tramas de la Pi por 500 ms -> parar.
  //    t_ult_trama se lee ANTES que millis(): si la ISR lo actualiza en medio, la resta no da negativa.
  unsigned long t_trama = t_ult_trama;
  if (!MODO_SIN_PI && estado_en_movimiento(estado) && millis() - t_trama > T_WATCHDOG_STM_MS) {
    banderas_fijas |= BAN_COM_PERDIDA;
    detener(EST_FALLA_COM);
    Consola.println(F("[WATCHDOG] Sin comandos de la Pi por 500 ms: carro detenido."));
  }

  // Avisar por serial apenas cambia el estado (una intersección puede durar menos de 200 ms)
  static uint8_t estado_anterior = 0xFF;
  uint8_t est = estado;
  if (est != estado_anterior) {
    estado_anterior = est;
    Consola.print(F("[ESTADO] "));
    Consola.print(millis());
    Consola.print(F(" ms -> "));
    Consola.println(estado_nombre(est));
  }

  // 3) Sensor de color: si hay medición nueva, leer, normalizar, clasificar y contar
  atender_sensor_color();

  // LED de la placa: indicador para probar con la powerbank, sin Monitor Serie
  actualizar_led();

  // 4) Refrescar la trama de estado cada 10 ms
  if (millis() - t_ult_publicacion >= T_PUBLICACION_STM_MS) {
    t_ult_publicacion = millis();
    publicar_estado();
  }

  // 5) Depuración por USB cada 200 ms
  if (millis() - last_serial_print >= 200) {
    last_serial_print = millis();

    // Calibrando: en vez de todo el bloque, repetir cada 1 s qué color hay que medir
    if (estado == EST_CALIBRACION) {
      static uint8_t n_aviso = 0;
      if (++n_aviso >= 5) { n_aviso = 0; cal_avisar_paso(); }
      return;                      // este bloque es lo último del loop
    }

    // Leer estado actual de los sensores IR
    int s1 = digitalRead(IR_S1);
    int s2 = digitalRead(IR_S2);
    int s3 = digitalRead(IR_S3);
    int s4 = digitalRead(IR_S4);
    int s5 = digitalRead(IR_S5);

    // Mostrar datos legibles en el Monitor Serial
    Consola.print(F("[SENSORES IR] S1: ")); Consola.print(s1);
    Consola.print(F(" | S2: ")); Consola.print(s2);
    Consola.print(F(" | S3 (Centro): ")); Consola.print(s3);
    Consola.print(F(" | S4: ")); Consola.print(s4);
    Consola.print(F(" | S5: ")); Consola.print(s5);
#if !USAR_S5
    Consola.print(F(" (ignorado)"));
#endif
    Consola.println();

    // Sensor de color: crudo, normalizado (por mil de C) y color confirmado
    Consola.print(F("[COLOR] C: ")); Consola.print(col_c);
    Consola.print(F(" R: ")); Consola.print(col_r);
    Consola.print(F(" G: ")); Consola.print(col_g);
    Consola.print(F(" B: ")); Consola.print(col_b);
    Consola.print(F(" | norm r: ")); Consola.print(color_normalizar(col_r, col_c));
    Consola.print(F(" g: ")); Consola.print(color_normalizar(col_g, col_c));
    Consola.print(F(" b: ")); Consola.print(color_normalizar(col_b, col_c));
    Consola.print(F(" | color: ")); Consola.print(color_nombre(color_actual));
    Consola.print(F(" | conteo R/G/B: ")); Consola.print(count_red);
    Consola.print(F("/")); Consola.print(count_green);
    Consola.print(F("/")); Consola.print(count_blue);
    if (color_sin_datos()) { Consola.print(F(" | SENSOR SIN DATOS: ")); Consola.print(causa_nombre(causa_color)); }
    Consola.print(F(" | reinicios: ")); Consola.print(n_reinicios_color);
#if COLOR_POR_INTERRUPCION
    Consola.print(F(" | INT: ")); Consola.print(n_int_color);
#endif
    Consola.println();

    // Copia consistente del estado de salidas
    noInterrupts();
    int32_t vi = vel_izq, vd = vel_der;            // int32: la velocidad rápida pasa de 32767
    const char* st = (const char*)motor_state;
    interrupts();

    Consola.print(F("[SALIDAS] Izq (IN1): ")); Consola.print(vi);
    Consola.print(F("/")); Consola.print(PWM_MAX);
    Consola.print(F(" | Der (IN3): ")); Consola.print(vd);
    Consola.print(F("/")); Consola.print(PWM_MAX);
    Consola.print(F(" || Motores: ")); Consola.print(st);
    Consola.print(F(" | Estado: ")); Consola.println(estado_nombre(estado));
    if (pid_activo) {
      Consola.print(F("[PID] e: ")); Consola.print(pid_e);
      Consola.print(F(" | u: ")); Consola.print(pid_u);
      Consola.print(F(" | I: ")); Consola.print(pid_i);
      Consola.print(pid_centrando ? F(" | CENTRANDO") : F(" | avanzando"));
      Consola.print(F(" | nivel vel: ")); Consola.println(vel_nivel);
    }

    Consola.print(F("[PROTOCOLO] ult_seq: ")); Consola.print(ult_seq);
    Consola.print(F(" (")); Consola.print(resultado_nombre(ult_resultado));
    Consola.print(F(") | colores: ")); Consola.print(cmd_nombre(cfg_color));
    Consola.print(F(" | bif: ")); Consola.print(cmd_nombre(cfg_bif));
    Consola.print(F(" | ms desde la ultima trama: ")); Consola.println(millis() - t_ult_trama);
  }
}

// Interrupción externa por cambio en cualquiera de los 5 sensores de línea
// Disposición: S1 (izq. extremo) - S2 - S3 (centro) - S4 - S5 (der. extremo)
// Motor A = izquierdo (IN1/IN2), Motor B = derecho (IN3/IN4)
// Seguimiento con PID: los 5 sensores (error de -2000 a +2000). Sin PID: S3 recto, S2/S4
// corrigen y S1/S5 corrigen más fuerte. S1 y S5 también deciden la rama en las bifurcaciones.
// También la llaman (con interrupciones apagadas) arrancar, reanudar e iniciar_accion,
// y las ISR de los temporizadores, para recalcular la salida sin esperar un cambio de pin.
void ISR_Linea() {
  uint8_t est = estado;
#if SEGUIR_EN_REVERSA
  // Retroceso de T_REVERSA_MS (verde): sigue la línea hacia atrás con la lógica invertida
  if (est == EST_ACT_REVERSA) { reversa_seguir(); return; }
#endif
  // Fuera de eso, solo sigue la línea avanzando
  if (est != EST_RUN && est != EST_BIFURCACION) return;

  const uint8_t ir = ir_bits();                  // bit0 = S1 ... bit4 = S5 (con USAR_S5 0, S5 nunca)
  const uint8_t n_ramas = contar_ramas(ir);      // grupos separados de sensores con línea
  const uint8_t n_activos = contar_bits(ir);     // sensores que ven la línea
  const unsigned long ahora_l = millis();

  // Intersección (sensor en PB9): la maniobra manda sobre todo lo demás
  if (est == EST_RUN && inter_fase != 0) {
    if (inter_fase == 1) {
      if (ahora_l - t_inter < T_INTER_AVANCE_MS) {
        set_motors(vel_avance, vel_avance, "INTER_AVANZA");   // primero un poco hacia adelante
        return;
      }
      inter_fase = 2;                    // ahora a girar
      t_inter = ahora_l;
      inter_s3_salio = false;
      inter_evento = 2;
    }
    if (!(ir & IR_S3_BIT)) inter_s3_salio = true;   // S3 dejó la línea por la que venía
    if (inter_s3_salio && (ir & IR_S3_BIT)) {
      terminar_interseccion(3);          // S3 encontró la línea nueva: sigue abajo, normal
    } else if (ahora_l - t_inter >= T_INTER_MAX_GIRO_MS) {
      terminar_interseccion(4);          // seguridad: no la encontró
    } else {
      // Gira apagando el motor del lado del giro y dejando el otro encendido
      if (lado_inter < 0) set_motors(0, VEL_INTER_GIRO, "INTER_GIRA_IZQ");
      else                set_motors(VEL_INTER_GIRO, 0, "INTER_GIRA_DER");
      return;
    }
  }

  // Una rama o ninguna: cuenta para terminar la bifurcación y para volver a armarla
  if (n_ramas >= 2) t_una_rama = 0;
  else if (t_una_rama == 0) t_una_rama = marca_tiempo(ahora_l);
  if (!bif_armada && est == EST_RUN && t_una_rama != 0 && ahora_l - t_una_rama >= T_REARME_BIF_MS)
    bif_armada = true;

  // Para el puente: cuándo se vio la línea al centro y si después pasó por un extremo
  if (ir & IR_S3_BIT) { t_ult_s3 = ahora_l; ext_desde_centro = false; }
  if (ir & (IR_EXT_IZQ | IR_EXT_DER)) ext_desde_centro = true;

  // ¿Se puede detectar una bifurcación ahora? (armada y sin bloqueo; la unión siempre)
  const bool es_union      = union_pendiente && ahora_l - t_fin_bif < T_UNION_MS;
  const bool bloqueada     = t_bloqueo_bif != 0 && ahora_l - t_bloqueo_bif < T_BLOQUEO_BIF_MS;
  const bool bif_detectable = bif_armada && (es_union || !bloqueada);

  // Mancha ancha: la cinta negra tapa como mucho 2 sensores vecinos. Si N_MANCHA o más
  // VECINOS ven "línea" a la vez (un solo grupo), es algo más ancho: se sigue recto.
  // Dos grupos separados (p. ej. 11011) no son mancha: son las dos ramas de una bifurcación.
  // Con BIF_PRIORIDAD, dentro de una bifurcación manda la rama elegida, no la mancha.
  if (n_activos) t_sin_linea = 0;
  if (n_activos >= N_MANCHA && n_ramas == 1 && !(BIF_PRIORIDAD && est == EST_BIFURCACION)) {
    set_motors(vel_avance, vel_avance, "MANCHA_RECTO");
    return;
  }

  const uint16_t v  = vel_avance;
  const uint16_t vg = (uint16_t)((uint32_t)v * PCT_GIRO / 100u);   // motor encendido al corregir

  // Puente sobre un segmento de color (ver T_PUENTE_MS)
#if PUENTE_COLOR
  if (est == EST_RUN) {
    if (n_activos == 0 && !puente && !ext_desde_centro && ahora_l - t_ult_s3 < T_CENTRO_MS) {
      puente = true;                    // se perdió todo poco después de ir centrado: segmento de color
      t_puente = ahora_l;
    }
    if (puente) {
      if (ir & (IR_S2_BIT | IR_S3_BIT | IR_S4_BIT)) {
        puente = false;                 // un sensor del medio volvió a ver la línea: seguirla ya
      } else if (ahora_l - t_puente >= T_PUENTE_MS) {
        puente = false;                 // se acabó el tiempo sin línea (no vuelve a entrar:
                                        // S3 no la ve hace más de T_CENTRO_MS)
      } else {
        set_motors(v, v, "PUENTE_COLOR");
        return;
      }
    }
  }
#endif

#if RECTO_EN_TAPE
  // Cruce del tape (ver RECTO_EN_TAPE): recto solo mientras los IR están sobre el tape
  if (est == EST_RUN && tape_fase != 0) {
    if (tape_fase == 1) {
      if (n_activos == 0) { tape_fase = 2; t_tape_cruce = ahora_l; }       // IR entraron al tape
      else if (ahora_l - t_tape_armado >= T_ESPERA_TAPE_MS) tape_fase = 0; // nunca llegaron
    }
    if (tape_fase == 2) {
      if (n_activos > 0 || ahora_l - t_tape_cruce >= T_MAX_TAPE_MS) {
        tape_fase = 0;                  // volvió a ver la línea (o se acabó el tiempo)
        tape_cruzado = true;
        t_sin_linea = 0;                // no buscar por el tiempo que estuvo sobre el tape
      } else {
        set_motors(v, v, "RECTO_TAPE");
        return;
      }
    }
  }
#endif

  // Bifurcación o unión (ver T_CONFIRMA_BIF_MS): dos ramas separadas durante T_CONFIRMA_BIF_MS
  if (est == EST_RUN) {
    if (n_ramas >= 2 && bif_detectable) {
      if (t_dos_ramas == 0) t_dos_ramas = marca_tiempo(ahora_l);
      if (ahora_l - t_dos_ramas < T_CONFIRMA_BIF_MS) {
        set_motors(v, v, "BIF_CONFIRMA");   // recto mientras se confirma (no girar a una rama)
        return;
      }
      bif_armada = false;                 // no volver a detectar la misma bifurcación
      t_dos_ramas = 0;
      t_bif = ahora_l;
      t_bloqueo_bif = marca_tiempo(ahora_l);  // empieza el lapso sin bifurcaciones nuevas
      bif_ir = ir;
      if (es_union) {
        bif_es_union = true;              // las ramas se juntan: seguir la rama por la que viene
        lado_bif = lado_ult_bif;
        bif_evento = 4;
      } else {
        bif_es_union = false;
        lado_bif = elegir_lado_bif(ir);   // 0 = SENSADO, todavía ningún extremo vio una rama
        bif_evento = 1;
      }
      union_pendiente = false;
      est = EST_BIFURCACION;
      estado = est;
      temporizador_iniciar(TIM_BIF, T_MAX_BIF_MS);
    } else {
      t_dos_ramas = 0;
    }
  }

  if (est == EST_BIFURCACION) {
    // Ya se ve una sola rama hace T_UNA_RAMA_MS: la otra quedó afuera, sigue normal
    if (t_una_rama != 0 && ahora_l - t_una_rama >= T_UNA_RAMA_MS) {
      temporizador_parar(TIM_BIF);
      terminar_bifurcacion();
      est = EST_RUN;
      // sigue abajo con el seguimiento normal
    } else {
      // SENSADO sin decidir: el primer extremo que ve una rama decide
      if (lado_bif == 0) {
        if      (ir & IR_EXT_IZQ)                     lado_bif = -1;   // (los dos a la vez: izquierda)
        else if (ir & IR_EXT_DER)                     lado_bif = +1;
        else if (ahora_l - t_bif >= T_DECIDIR_BIF_MS) lado_bif = -1;
        if (lado_bif != 0) bif_evento = 2;
      }
      if (lado_bif == 0) {
        if (n_ramas >= 2) { set_motors(v, v, "BIF_ESPERA"); return; }   // recto entre las dos ramas
        // se ve una sola rama (o nada) mientras decide: abajo, seguimiento normal
      } else {
        // Seguir SOLO el grupo de sensores del lado elegido; la otra rama se ignora
        const uint8_t m = rama_del_lado(ir, lado_bif);
        if (m == 0) {                     // no se ve nada: girar hacia el lado elegido
          girar_hacia(lado_bif, vg, "BIF_BUSCA_IZQ", "BIF_BUSCA_DER");
        } else if (m & IR_S3_BIT) {       // la rama elegida está en S3: recto
          set_motors(v, v, "BIF_RECTO");
        } else {                          // en S1/S2: izquierda; en S4/S5: derecha
          const int8_t lado_m = (m & (IR_EXT_IZQ | IR_S2_BIT)) ? -1 : +1;
          if (BIF_SOLO_LADO && lado_m != lado_bif) {
            set_motors(v, v, "BIF_RECTO");    // está hacia el otro lado: puede ser la otra rama
          } else {
            ultimo_lado = lado_m;
            girar_hacia(lado_m, vg, "BIF_GIRA_IZQ", "BIF_GIRA_DER");
          }
        }
        return;
      }
    }
  }

#if BIF_PRIORIDAD
  // Posible inicio de una Y (cinta ancha con S3): recto, sin que el PID gire hacia la rama
  // que apareció primero, hasta que las ramas se separen (arriba se detecta) o pase
  // T_BIF_POSIBLE_MS. pid_e y ultimo_lado se actualizan: si la línea se pierde (una esquina
  // en vez de una Y), el seguimiento la busca hacia el lado correcto.
  if (est == EST_RUN && bif_detectable && n_ramas == 1 && (ir & IR_S3_BIT) && n_activos >= 3) {
    if (t_bif_posible == 0) t_bif_posible = marca_tiempo(ahora_l);
    if (ahora_l - t_bif_posible < T_BIF_POSIBLE_MS) {
      const int32_t e = error_linea(ir);
      pid_e = e;
      if (e != 0) ultimo_lado = (e > 0) ? +1 : -1;
      set_motors(v, v, "BIF_POSIBLE");
      return;
    }
  } else {
    t_bif_posible = 0;
  }
#endif

  // Durante el bloqueo después de una bifurcación: solo la rama del lado elegido
  uint8_t irs = ir;
#if BIF_SOLO_LADO
  if (est == EST_RUN && lado_post_bif != 0 && bloqueada) irs = ir_del_lado(ir, lado_post_bif);
#endif

  // Seguimiento normal con el PID (si está activo)
  if (pid_activo) {
    pid_seguir(irs);
    return;
  }

  // Sin PID: S3 recto; S2/S4 corrigen; S1/S5 solos corrigen igual (línea muy a un lado).
  // Si dos sensores opuestos ven línea a la vez, manda el de la izquierda.
  const uint8_t ir_lado = irs;
  if (ir_lado & IR_S3_BIT) {
    ultimo_lado = 0;                    // centrado: los dos a vel_avance (normal o rápida)
    set_motors(v, v, "AVANZA");
  }
  else if (ir_lado & (IR_S2_BIT | IR_S4_BIT)) {
    ultimo_lado = (ir_lado & IR_S2_BIT) ? -1 : +1;
    girar_hacia(ultimo_lado, vg, "CORRIGE_IZQ", "CORRIGE_DER");
  }
  else if (ir_lado) {                   // solo S1 y/o S5
    ultimo_lado = (ir_lado & IR_EXT_IZQ) ? -1 : +1;
    girar_hacia(ultimo_lado, vg, "EXTREMO_IZQ", "EXTREMO_DER");
  }
  else {
    // Ningún sensor ve la línea
    if (t_sin_linea == 0) t_sin_linea = marca_tiempo(ahora_l);
    if (ahora_l - t_sin_linea >= T_BUSQUEDA_MS && ultimo_lado != 0) {
      // Hace rato que no la ve: la busca girando hacia donde la vio por última vez
      girar_hacia(ultimo_lado, vg, "BUSCA_IZQ", "BUSCA_DER");
    }
    else if (vel_izq > 0 && vel_der > 0 && vel_izq == vel_der) {
      // Iba recto: sigue recto, pero con la velocidad actual (p. ej. al terminar la rápida)
      set_motors(v, v, (const char*)motor_state);
    }
    // Si iba corrigiendo, mantiene la corrección (curva)
  }
}

// Gira hacia un lado frenando la rueda de ese lado (VEL_CORR) y con la otra a vg.
// lado < 0: izquierda (estado st_izq); lado > 0: derecha (estado st_der).
void girar_hacia(int8_t lado, uint16_t vg, const char* st_izq, const char* st_der) {
  if (lado < 0) set_motors(VEL_CORR, vg, st_izq);
  else          set_motors(vg, VEL_CORR, st_der);
}

// Interrupción del sensor de intersección (PB9, CHANGE). Al activarse en RUN empieza la
// maniobra; al desactivarse (sin maniobra en curso) se puede detectar la siguiente.
void ISR_Interseccion() {
  const bool activo = (digitalRead(IR_INTER) == INTER_ACTIVO);
  if (!activo) {
    if (inter_fase == 0) inter_armada = true;
    return;
  }
  if (!inter_armada || inter_fase != 0 || estado != EST_RUN) return;
  if (t_ult_inter != 0 && millis() - t_ult_inter < T_MUERTO_INTER_MS) {
    inter_evento = 5;                    // dentro del tiempo muerto: se ignora
    return;
  }
  inter_armada = false;
  inter_fase = 1;
  t_inter = millis();
  t_ult_inter = marca_tiempo(t_inter);   // empieza el tiempo muerto
  inter_evento = 1;
  ISR_Linea();                           // empieza a avanzar ya
}

// Fin de la maniobra de intersección: vuelve el seguimiento normal (el PID empieza de cero,
// porque motor_state ya no es "PID"). ev: 3 = S3 encontró la línea, 4 = giro máximo.
void terminar_interseccion(uint8_t ev) {
  inter_fase = 0;
  inter_evento = ev;
  ultimo_lado = lado_inter;              // si la pierde enseguida, la busca hacia ese lado
  t_sin_linea = 0;
  bif_armada = false;                    // las líneas del cruce no son una bifurcación:
  t_una_rama = 0;                        // se rearma con una sola rama T_REARME_BIF_MS
  inter_armada = (digitalRead(IR_INTER) != INTER_ACTIVO);   // si sigue activo, esperar a que se suelte
}

// Muestra qué acción tiene cada color y cómo se resuelve la bifurcación
void imprimir_config() {
  if (cfg_color) {
    Consola.print(F("[CONFIG] R: ")); Consola.print(accion_nombre(color_accion(cfg_color, COLOR_ROJO)));
    Consola.print(F(" | G: ")); Consola.print(accion_nombre(color_accion(cfg_color, COLOR_VERDE)));
    Consola.print(F(" | B: ")); Consola.print(accion_nombre(color_accion(cfg_color, COLOR_AZUL)));
  } else {
    Consola.print(F("[CONFIG] colores: sin configurar"));
  }
  Consola.print(F(" | bifurcación: "));
  if (cfg_bif) Consola.print(bif_nombre(cfg_bif)); else Consola.print(F("sin configurar"));
  Consola.print(F(" | intersección: ")); Consola.print(lado_inter < 0 ? F("izquierda") : F("derecha"));
  Consola.print(F(" | nivel vel: ")); Consola.print(vel_nivel);
  Consola.print(F(" | PID: ")); Consola.println(pid_activo ? F("activo") : F("desactivado"));
}

// Lado de la bifurcación según cfg_bif. SENSADO: hacia el extremo que ya ve una rama al
// detectarla; si los dos, izquierda; si ninguno, 0 (se decide en ISR_Linea).
int8_t elegir_lado_bif(uint8_t ir) {
  if (cfg_bif == CMD_BIF_DERECHA)   return +1;
  if (cfg_bif == CMD_BIF_IZQUIERDA) return -1;
  if (ir & IR_EXT_IZQ) return -1;
  if (ir & IR_EXT_DER) return +1;
  return 0;
}

// Fin de una bifurcación o de una unión (lo llaman ISR_Linea y ISR_FinBifurcacion)
void terminar_bifurcacion() {
  estado = EST_RUN;
  bif_evento = 3;
  lado_post_bif = lado_bif;             // durante el bloqueo se sigue respetando este lado
  if (bif_es_union) {
    union_pendiente = false;            // ya se pasó la unión
  } else {
    union_pendiente = true;             // la próxima vez que se vean dos ramas es la unión
    lado_ult_bif = lado_bif;
    t_fin_bif = millis();
  }
}

// Cantidad de grupos de sensores vecinos con línea (bit0 = S1 ... bit4 = S5).
// 00100 -> 1, 01100 -> 1, 01010 -> 2, 10001 -> 2, 10101 -> 3, 00000 -> 0
uint8_t contar_ramas(uint8_t ir) {
  uint8_t n = 0, anterior = 0;
  for (uint8_t i = 0; i < 5; i++) {
    uint8_t b = (ir >> i) & 1u;
    if (b && !anterior) n++;
    anterior = b;
  }
  return n;
}

// Solo el grupo de más a la izquierda (lado < 0) o el de más a la derecha (lado > 0)
// Ej.: 11011 (S1 S2 + S4 S5) izquierda -> S1 S2; derecha -> S4 S5
uint8_t rama_del_lado(uint8_t ir, int8_t lado) {
  uint8_t m = 0;
  if (lado < 0) {
    uint8_t i = 0;
    while (i < 5 && !((ir >> i) & 1u)) i++;
    while (i < 5 && ((ir >> i) & 1u)) { m |= (uint8_t)(1u << i); i++; }
  } else {
    int8_t i = 4;
    while (i >= 0 && !((ir >> i) & 1u)) i--;
    while (i >= 0 && ((ir >> i) & 1u)) { m |= (uint8_t)(1u << i); i--; }
  }
  return m;
}

// La rama del lado elegido: el grupo de más a ese lado y, si ese grupo pasa por S3, sin sus
// sensores del otro lado de S3 (la otra rama todavía pegada). Ej. lado derecho: 01100 -> 00100,
// 01010 -> 00010; una línea solo del otro lado (01000) se deja igual.
uint8_t ir_del_lado(uint8_t ir, int8_t lado) {
  uint8_t m = rama_del_lado(ir, lado);
  if (m & IR_S3_BIT)
    m &= (lado > 0) ? (uint8_t)(IR_S3_BIT | IR_S4_BIT | IR_EXT_DER) : (uint8_t)(IR_EXT_IZQ | IR_S2_BIT | IR_S3_BIT);
  return m;
}

// ============================================================================
// ACCIONES POR COLOR (TIM3) Y FIN DE LA BIFURCACIÓN (TIM4)
// ============================================================================

// TIM3 (un disparo): terminó el freno de 10 s o el retroceso de 3 s -> sigue avanzando
void ISR_FinAccion() {
  uint8_t est = estado;
  if (est != EST_ACT_FRENO && est != EST_ACT_REVERSA) return;   // se detuvo antes (STOP)
  if (est == EST_ACT_REVERSA) fin_reversa = true;
  reanudar();
}

// TIM4 (un disparo): T_MAX_BIF_MS de seguridad -> vuelve al seguimiento normal
void ISR_FinBifurcacion() {
  if (estado != EST_BIFURCACION) return;
  terminar_bifurcacion();
  ISR_Linea();
}

// Vuelve a RUN después de una acción. Si ningún sensor del medio ve la línea en ese
// momento, ISR_Linea mantendría la salida anterior (detenido o en reversa): se avanza recto.
void reanudar() {
  noInterrupts();
  estado = EST_RUN;
  t_sin_linea = 0;                                 // el tiempo detenido no cuenta como "sin línea"
  ISR_Linea();
  if (vel_izq <= 0 && vel_der <= 0) set_motors(vel_avance, vel_avance, "AVANZA");
  interrupts();
}

// Ejecuta la acción del color (lo llama loop, desde segmento_nuevo)
void iniciar_accion(uint8_t acc) {
  if (acc == ACC_NINGUNA) return;
  noInterrupts();
  if (acc == ACC_VELOCIDAD) {
    // No acelera todavía: espera a que los IR terminen de cruzar el tape (ver ISR_Tick)
    rapido_pendiente = true;
    t_rapido_pendiente = millis();
    if (tape_fase != 0) tape_cruzado = false;      // esperar el cruce de ESTE tape
    interrupts();
    Consola.println(F("[ACCION] Velocidad RAPIDA: empieza al terminar de cruzar el tape"));
    return;
  }
  temporizador_parar(TIM_BIF);                     // una acción termina la bifurcación
  inter_fase = 0;                                  // ... y la maniobra de intersección
  if (acc == ACC_FRENAR) {
    estado = EST_ACT_FRENO;
    stop_motors();
    temporizador_iniciar(TIM_ACCION, T_FRENO_MS);
  } else {                                         // ACC_RETROCEDER
    estado = EST_ACT_REVERSA;
    ignorar_segmentos = 1;                         // al volver se pasa otra vez por este segmento
#if SEGUIR_EN_REVERSA
    rev_e = 0;                                     // sin línea al empezar: recto hacia atrás
    ISR_Linea();                                   // empieza ya a seguir la línea en reversa
#else
    set_motors(-(int32_t)VEL_REVERSA, -(int32_t)VEL_REVERSA, "RETROCEDE");
#endif
    temporizador_iniciar(TIM_ACCION, T_REVERSA_MS);
  }
  interrupts();
  Consola.print(F("[ACCION] ")); Consola.println(accion_nombre(acc));
}

// Valor de recarga (ARR) para "ms" milisegundos con ticks de 0.5 ms
uint16_t temp_recarga(uint32_t ms) {
  return (uint16_t)(ms * TEMP_TICKS_MS - 1);
}

// Deja un temporizador de 16 bits detenido, a 2 kHz, sin salidas en sus pines y con la
// interrupción de actualización en "isr". El UG carga el prescaler sin interrumpir (URS).
void temporizador_preparar(timer_dev *t, uint32_t cr1, uint16_t recarga, voidFuncPtr isr) {
  timer_pause(t);
  t->regs.gen->CR1  = cr1;
  t->regs.gen->DIER = 0;
  t->regs.gen->CCER = 0;                             // sin salidas en los pines del timer
  timer_set_prescaler(t, TEMP_PRESCALER);            // 2 kHz (0.5 ms)
  timer_set_reload(t, recarga);
  timer_set_count(t, 0);
  timer_generate_update(t);                          // carga el prescaler
  t->regs.gen->SR = 0;
  timer_attach_interrupt(t, TIMER_UPDATE_INTERRUPT, isr);
}

// "Un disparo": cuenta hasta el valor pedido, genera UNA interrupción y se detiene (OPM)
void temporizador_config(timer_dev *t, voidFuncPtr isr) {
  temporizador_preparar(t, TIMER_CR1_URS | TIMER_CR1_OPM, 1, isr);
}

void temporizador_iniciar(timer_dev *t, uint32_t ms) {
  timer_pause(t);
  timer_set_reload(t, temp_recarga(ms));
  timer_set_count(t, 0);
  t->regs.gen->SR = 0;
  timer_resume(t);
}

// Repetitivo: una interrupción de actualización cada "ms" (sin OPM)
void temporizador_periodico(timer_dev *t, uint32_t ms, voidFuncPtr isr) {
  temporizador_preparar(t, TIMER_CR1_URS, temp_recarga(ms), isr);
  timer_resume(t);
}

void temporizador_parar(timer_dev *t) {
  timer_pause(t);
  t->regs.gen->SR = 0;                               // descarta una interrupción pendiente
}

// ============================================================================
// I2C POR SOFTWARE (PB10 = SCL, PB11 = SDA) PARA EL SENSOR DE COLOR
// ============================================================================
// Solo se usa desde loop (nunca desde una interrupción). Si una interrupción corta a mitad
// de un bit, el reloj solo se alarga: el I2C lo tolera. Ninguna espera es infinita.

static inline void sw_scl(bool alto) { digitalWrite(SCL_COLOR, alto ? HIGH : LOW); }
static inline void sw_sda(bool alto) { digitalWrite(SDA_COLOR, alto ? HIGH : LOW); }
static inline bool sw_sda_alto()     { return digitalRead(SDA_COLOR) == HIGH; }
static inline void sw_espera()       { delayMicroseconds(I2C_SW_MEDIO_US); }

// Suelta SCL y espera a que suba. false si sigue en bajo (sensor sin alimentación,
// cable suelto o una línea retenida): ahí se abandona la transferencia.
static bool sw_scl_sube() {
  sw_scl(true);
  const unsigned long t = micros();
  while (digitalRead(SCL_COLOR) != HIGH)
    if (micros() - t > I2C_SW_TIMEOUT_US) return false;
  return true;
}

// Deja PB10/PB11 como open-drain con las dos líneas sueltas
void i2c_sw_iniciar() {
  digitalWrite(SCL_COLOR, HIGH);
  digitalWrite(SDA_COLOR, HIGH);
  pinMode(SCL_COLOR, OUTPUT_OPEN_DRAIN);
  pinMode(SDA_COLOR, OUTPUT_OPEN_DRAIN);
  digitalWrite(SCL_COLOR, HIGH);
  digitalWrite(SDA_COLOR, HIGH);
}

// Si el sensor quedó con SDA en bajo (se cortó a mitad de un byte), hasta 9 pulsos de reloj
// para que termine de soltarla
static bool sw_liberar_bus() {
  for (uint8_t i = 0; i < 9 && !sw_sda_alto(); i++) {
    sw_scl(false); sw_espera();
    if (!sw_scl_sube()) return false;
    sw_espera();
  }
  return sw_sda_alto();
}

// START (o START repetido): SDA baja con SCL en alto
static bool sw_start() {
  sw_sda(true);
  if (!sw_scl_sube()) return false;
  sw_espera();
  if (!sw_sda_alto() && !sw_liberar_bus()) return false;
  sw_sda(false); sw_espera();
  sw_scl(false); sw_espera();
  return true;
}

// STOP: SDA sube con SCL en alto. Se llama siempre al final, aunque la transferencia falle.
static bool sw_stop() {
  sw_sda(false); sw_espera();
  bool ok = sw_scl_sube();
  sw_espera();
  sw_sda(true); sw_espera();
  return ok && sw_sda_alto();
}

// Envía un byte. true si el sensor respondió ACK.
static bool sw_escribir_byte(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    sw_sda((b & 0x80) != 0); b <<= 1;
    sw_espera();
    if (!sw_scl_sube()) return false;
    sw_espera();
    sw_scl(false);
  }
  sw_sda(true); sw_espera();                    // el sensor maneja SDA para el ACK
  if (!sw_scl_sube()) return false;
  const bool ack = !sw_sda_alto();
  sw_espera();
  sw_scl(false);
  return ack;
}

// Recibe un byte. ack = true para pedir otro byte después, false en el último.
static bool sw_leer_byte(uint8_t *b, bool ack) {
  uint8_t v = 0;
  sw_sda(true);
  for (uint8_t i = 0; i < 8; i++) {
    sw_espera();
    if (!sw_scl_sube()) return false;
    v = (uint8_t)((v << 1) | (sw_sda_alto() ? 1 : 0));
    sw_espera();
    sw_scl(false);
  }
  sw_sda(!ack); sw_espera();
  if (!sw_scl_sube()) return false;
  sw_espera();
  sw_scl(false);
  sw_sda(true);
  *b = v;
  return true;
}

// Escribe n bytes en el dispositivo dir (7 bits)
bool i2c_sw_escribir(uint8_t dir, const uint8_t *datos, uint8_t n) {
  bool ok = sw_start() && sw_escribir_byte((uint8_t)(dir << 1));
  for (uint8_t i = 0; ok && i < n; i++) ok = sw_escribir_byte(datos[i]);
  const bool fin = sw_stop();
  return ok && fin;
}

// Escribe el byte de comando y lee n bytes con START repetido (una sola transacción)
bool i2c_sw_leer(uint8_t dir, uint8_t cmd, uint8_t *buf, uint8_t n) {
  bool ok = sw_start() && sw_escribir_byte((uint8_t)(dir << 1)) && sw_escribir_byte(cmd) &&
            sw_start() && sw_escribir_byte((uint8_t)((dir << 1) | 1));
  for (uint8_t i = 0; ok && i < n; i++) ok = sw_leer_byte(&buf[i], i + 1 < n);
  const bool fin = sw_stop();
  return ok && fin;
}

// ============================================================================
// SENSOR DE COLOR TCS34725 (I2C por software, el STM32 es el maestro)
// ============================================================================

// ISR del pin INT del TCS34725: terminó una medición. No se hace I2C aquí (el I2C por
// software corre solo en loop). Solo se avisa a loop.
void ISR_Color() {
  color_listo = true;
  n_int_color++;
}

// ISR de TIM1, cada T_TICK_MS (base de tiempo):
//  - avisa a loop que toca consultar el sensor (sin I2C aquí; con INT es el respaldo)
//  - termina la velocidad rápida a los T_RAPIDO_MS
//  - termina el puente si pasó T_PUENTE_MS sin que S3 vuelva a ver la línea
//  - vuelve a revisar los 5 IR: si se perdió una interrupción de cambio de pin (un pulso
//    muy corto cuando la línea cruza un sensor), la salida se corrige en <= 5 ms
void ISR_Tick() {
  color_consultar = true;                // sondeo del color (con INT es el respaldo)
  pid_toca = true;                       // el PID se recalcula una vez por tick (5 ms)
  ISR_Linea();                           // RUN, BIFURCACION y el retroceso siguiendo la línea
  // Frenado o retrocediendo: el cruce armado no vence (se cruza al seguir avanzando)
  if (tape_fase == 1 && estado != EST_RUN && estado != EST_BIFURCACION) t_tape_armado = millis();
  // Azul pendiente: acelerar cuando los IR terminaron de cruzar el tape
  if (rapido_pendiente && estado == EST_RUN) {
    if (tape_cruzado || millis() - t_rapido_pendiente >= T_MAX_ESPERA_RAPIDO_MS) {
      rapido_pendiente = false;
      vel_avance = vel_rapida();
      ticks_rapido = (uint16_t)(T_RAPIDO_MS / T_TICK_MS);
      inicio_rapido = true;
      ISR_Linea();                       // aplica la velocidad rápida ya
    }
  }
  if (ticks_rapido && --ticks_rapido == 0) {
    vel_avance = vel_normal();
    fin_rapido = true;
    ISR_Linea();                         // aplica la velocidad normal ya (si está avanzando)
  }
  if (puente && millis() - t_puente >= T_PUENTE_MS) {
    puente = false;
    ISR_Linea();                         // vuelve a las reglas normales con lo que ven los IR
  }
}

// Lee n registros seguidos del TCS34725 en UNA transacción (auto-incremento).
// Leer los 8 bytes juntos asegura que C, R, G y B son de la misma medición.
bool tcs_leer(uint8_t reg, uint8_t *buf, uint8_t n) {
  return i2c_sw_leer(TCS34725_ADDRESS,
                     (uint8_t)(TCS34725_COMMAND_BIT | TCS34725_AUTOINCREMENTO | reg), buf, n);
}

// Escribe un registro del TCS34725
bool tcs_escribir(uint8_t reg, uint8_t valor) {
  const uint8_t d[2] = { (uint8_t)(TCS34725_COMMAND_BIT | reg), valor };
  return i2c_sw_escribir(TCS34725_ADDRESS, d, 2);
}

// Borra la interrupción del sensor (AINT) y suelta el pin INT
bool tcs_limpiar_interrupcion() {
  const uint8_t d[1] = { (uint8_t)TCS34725_LIMPIAR_INT };
  return i2c_sw_escribir(TCS34725_ADDRESS, d, 1);
}

// Revisa el ID y deja el sensor midiendo, con interrupción en cada fin de medición.
// Hace lo mismo que tcs.begin() + write8(PERS) + setInterrupt(true) + clearInterrupt().
bool tcs_iniciar() {
  uint8_t id;
  if (!tcs_leer(TCS34725_ID, &id, 1)) return false;
  if (id != 0x44 && id != 0x4D && id != 0x10) {
    Consola.print(F("[ERROR] ID del sensor de color inesperado: 0x")); Consola.println(id, HEX);
    return false;
  }
  if (!tcs_escribir(TCS34725_ATIME,   COLOR_T_INTEGRACION))  return false;  // 24 ms
  if (!tcs_escribir(TCS34725_CONTROL, TCS34725_GAIN_4X))     return false;  // ganancia 4x
  if (!tcs_escribir(TCS34725_PERS,    TCS34725_PERS_NONE))   return false;  // INT en cada medición
  if (!tcs_escribir(TCS34725_ENABLE,  TCS34725_ENABLE_PON))  return false;  // encender
  delay(3);                                                                 // 2.4 ms de arranque
  if (!tcs_escribir(TCS34725_ENABLE,  TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN | TCS34725_ENABLE_AIEN))
    return false;                                                           // medir + interrupción
  return tcs_limpiar_interrupcion();                                        // INT arranca en alto
}

void registrar_falla_color() {
  if (fallas_color < 255) fallas_color++;
  if (fallas_color >= 5) color_falla = true;     // la Pi lo ve como BAN_SENSOR_COLOR_FALLA
  if (color_falla && cal_restantes) {            // no se puede terminar la medición
    cal_restantes = 0;
    Consola.println(F("[CAL] Medición cancelada: el sensor de color no responde."));
  }
}

// Conecta el sensor: revisa los pull-ups, prepara el I2C por software y configura el
// TCS34725. Sin pull-ups (módulo sin 3.3 V o cable suelto) no se intenta nada.
bool tcs_conectar() {
  const bool pullups = bus_con_pullups(SCL_COLOR, SDA_COLOR);
  i2c_sw_iniciar();                  // PB10/PB11 vuelven a open-drain, con las líneas sueltas
  if (!pullups) { causa_color = CAUSA_SIN_PULLUPS; return false; }
  if (!tcs_iniciar()) { causa_color = CAUSA_NO_RESPONDE; return false; }
  return true;                       // causa_color se borra al leer la primera medición
}

const __FlashStringHelper* causa_nombre(uint8_t c) {
  switch (c) {
    case CAUSA_SIN_PULLUPS: return F("SIN PULL-UPS (sensor sin alimentación o cable suelto)");
    case CAUSA_NO_RESPONDE: return F("NO CONTESTA POR I2C");
    default:                return F("NO ENTREGA MEDICIONES");
  }
}

// true si el sensor no está entregando mediciones (no se encontró, falla el I2C o pasó
// T_SIN_DATO_COLOR_MS sin una medición nueva: con 24 ms de integración debería haber ~12)
bool color_sin_datos() {
  return !tcs_ok || color_falla || millis() - t_ult_dato_color > T_SIN_DATO_COLOR_MS;
}

// Llamada en cada vuelta de loop. Solo hace I2C cuando hay (o puede haber) dato nuevo.
void atender_sensor_color() {
  unsigned long ahora = millis();

  // Recuperación: si el sensor dejó de medir (por ejemplo, se reinició por una caída de
  // tensión al arrancar los motores y quedó apagado), se vuelve a configurar
  if (color_sin_datos()) {
    if (ahora - t_ult_reintento_color >= T_REINTENTO_COLOR_MS) {
      t_ult_reintento_color = ahora;
      if (tcs_ok) causa_color = CAUSA_SIN_MEDICIONES;   // estaba conectado pero no mide
      bool antes = tcs_ok;
      tcs_ok = tcs_conectar();
      if (tcs_ok) {
        if (n_reinicios_color < 0xFFFF) n_reinicios_color++;
        fallas_color = 0;
        color_falla = false;
        t_ult_dato_color = ahora;
        Consola.print(F("[COLOR] Sensor reiniciado (vez ")); Consola.print(n_reinicios_color);
        Consola.println(F(")."));
        if (!cal_valida) Consola.println(F("[COLOR] No hay calibración: envíe 'c' para calibrar."));
      } else if (antes) {
        Consola.print(F("[COLOR] El sensor no responde (")); Consola.print(causa_nombre(causa_color));
        Consola.println(F("): se reintenta cada 0.5 s."));
      }
    }
    if (!tcs_ok) return;
  }
  bool consultar = color_consultar;     // lo levanta ISR_Tick (TIM1) cada T_TICK_MS
  color_consultar = false;
  bool hay_dato = false;

  if (color_listo) {                    // aviso del pin INT
    color_listo = false;
    hay_dato = true;
  } else if (consultar) {
    t_ult_consulta_color = ahora;
    uint8_t st;
    if (!tcs_leer(TCS34725_STATUS, &st, 1)) { registrar_falla_color(); return; }
    hay_dato = (st & TCS34725_STATUS_AINT) != 0;      // AINT = medición nueva sin leer
  }
  if (!hay_dato) return;
  t_ult_consulta_color = ahora;

  uint8_t b[8];                         // CDATAL, CDATAH, RDATAL, ... BDATAH (0x14..0x1B)
  if (!tcs_leer(TCS34725_CDATAL, b, 8)) { registrar_falla_color(); return; }
  tcs_limpiar_interrupcion();           // borra AINT y suelta INT: la próxima medición da un flanco nuevo
  fallas_color = 0;
  color_falla = false;
  t_ult_dato_color = ahora;
  causa_color = CAUSA_NINGUNA;

  col_c = (uint16_t)(b[0] | (b[1] << 8));
  col_r = (uint16_t)(b[2] | (b[3] << 8));
  col_g = (uint16_t)(b[4] | (b[5] << 8));
  col_b = (uint16_t)(b[6] | (b[7] << 8));
  if (estado == EST_CALIBRACION) cal_muestra();   // calibrando: la medición es una muestra
  else                           procesar_color();
}

// Decide qué color hay bajo el sensor comparando con las 5 referencias de la calibración.
// Cada medición se describe con 4 números:
//   r, g, b normalizados (canal * 1000 / C): el color, sin importar cuánta luz llega
//   brillo = C * 1000 / C_blanco: qué tan clara es la superficie (separa negro y blanco)
// Se elige la referencia más cercana (distancia al cuadrado; el brillo pesa la mitad).
// Si la segunda más cercana está casi igual de cerca (borde entre dos colores), la
// medición se descarta como INDETERMINADO. NEGRO y BLANCO cuentan como "ningún color".
uint8_t clasificar_color(uint16_t c, uint16_t r, uint16_t g, uint16_t b) {
  if (c >= CUENTA_MAX_COLOR) return COLOR_INDETERMINADO;              // saturado
  uint16_t n[3] = { color_normalizar(r, c), color_normalizar(g, c), color_normalizar(b, c) };
  for (uint8_t i = 0; i < 3; i++) if (n[i] > N_MAX) n[i] = N_MAX;
  const uint32_t c_blanco = ref_c[1] ? ref_c[1] : 1;                   // paso 1 = BLANCO
  uint32_t brillo = (uint32_t)c * 1000u / c_blanco;
  if (brillo > BRILLO_MAX) brillo = BRILLO_MAX;

  uint32_t mejor = 0xFFFFFFFFu, segundo = 0xFFFFFFFFu;
  uint8_t paso_mejor = 0;
  for (uint8_t k = 0; k < CAL_PASOS; k++) {
    uint32_t brillo_ref = (uint32_t)ref_c[k] * 1000u / c_blanco;
    if (brillo_ref > BRILLO_MAX) brillo_ref = BRILLO_MAX;
    int32_t d0 = (int32_t)n[0] - (int32_t)ref_n[k][0];
    int32_t d1 = (int32_t)n[1] - (int32_t)ref_n[k][1];
    int32_t d2 = (int32_t)n[2] - (int32_t)ref_n[k][2];
    int32_t db = ((int32_t)brillo - (int32_t)brillo_ref) / 2;
    uint32_t d = (uint32_t)(d0 * d0) + (uint32_t)(d1 * d1) + (uint32_t)(d2 * d2) + (uint32_t)(db * db);
    if (d < mejor)        { segundo = mejor; mejor = d; paso_mejor = k; }
    else if (d < segundo) { segundo = d; }
  }
  if ((uint64_t)segundo * 100u < (uint64_t)mejor * MARGEN_AMBIGUO_PCT)
    return COLOR_INDETERMINADO;                                        // ambiguo
  uint8_t col = cal_color_paso(paso_mejor);
  return (col == COLOR_NEGRO || col == COLOR_BLANCO) ? COLOR_NINGUNO : col;
}

// Antirrebote y conteo. Un color se acepta tras N_CONFIRMA mediciones iguales
// seguidas, y un segmento se cuenta una sola vez: para volver a contar hay que
// salir del segmento (NINGUNO confirmado) o pasar a otro color.
void procesar_color() {
  if (!cal_valida) return;                           // sin referencias no se puede clasificar
  uint8_t c = clasificar_color(col_c, col_r, col_g, col_b);
  if (c == COLOR_ROJO || c == COLOR_VERDE || c == COLOR_AZUL)
  {
    t_ult_color_visto = millis();
    noInterrupts();                                  // arma el cruce del tape (RECTO_EN_TAPE)
    t_tape_armado = t_ult_color_visto;
    if (tape_fase == 0) tape_fase = 1;
    interrupts();
  }
  if (c == color_candidato) {
    if (n_iguales < 255) n_iguales++;
  } else {
    color_candidato = c;
    n_iguales = 1;
  }
  if (n_iguales < N_CONFIRMA) return;

  color_actual = c;                                  // lo que ve la Pi en ST_COLOR
  if (c == COLOR_NINGUNO) { ultimo_contado = COLOR_NINGUNO; return; }
  if (c == COLOR_INDETERMINADO || c == ultimo_contado) return;
  ultimo_contado = c;
  segmento_nuevo(c);
}

// El carro entró a un segmento de color: contar y ejecutar su acción.
// Después de retroceder, el carro vuelve a pasar por los segmentos que cruzó en reversa
// y por el que disparó el retroceso: esos no se cuentan ni repiten la acción.
void segmento_nuevo(uint8_t c) {
  uint8_t est = estado;
  if (est == EST_ACT_REVERSA) {                  // cruzando hacia atrás: se volverá a pasar
    if (ignorar_segmentos < 255) ignorar_segmentos++;
    return;
  }
  // Solo se cuenta avanzando por la pista (no detenido ni frenando)
  if (est != EST_RUN && est != EST_BIFURCACION) return;
  if (ignorar_segmentos) {
    ignorar_segmentos--;
    aviso_segmento(c); Consola.println(F(" ya contado (de vuelta tras retroceder)"));
    return;
  }

  // Un color por vuelta: si este color ya se hizo y faltan otros, no se ejecuta
  const uint8_t bit = (uint8_t)(1u << (c - COLOR_ROJO));     // ROJO=1, VERDE=2, AZUL=3
  const bool repetido = false;                    // sin "un color por vuelta": cada segmento cuenta y acciona
  if (repetido && !CONTAR_REPETIDOS) {
    aviso_segmento(c); Consola.println(F(" ignorado: ya se hizo en esta vuelta (faltan otros colores)"));
    return;
  }

  uint16_t *cuenta = (c == COLOR_ROJO) ? &count_red : (c == COLOR_VERDE) ? &count_green : &count_blue;
  if (*cuenta < 0xFFFFu) (*cuenta)++;
  aviso_segmento(c); Consola.print(F(" #")); Consola.println(*cuenta);
  t_led_color = millis();                         // el LED queda encendido T_LED_COLOR_MS
  if (repetido) {                                 // CONTAR_REPETIDOS: contado, sin acción
    Consola.println(F("[COLOR] Acción omitida: ese color ya se hizo en esta vuelta"));
    return;
  }

  colores_vuelta |= bit;
  if (colores_vuelta == TODOS_LOS_COLORES) {
    colores_vuelta = 0;                           // ya se hicieron los 3: vuelta nueva
    Consola.println(F("[COLOR] Vuelta completa (rojo, verde y azul): se habilitan los 3 colores"));
  }
  iniciar_accion(color_accion(cfg_color, c));    // cfg_color = 0 -> ACC_NINGUNA
}

// "[COLOR] Segmento <color>" (sin salto de línea): el resto del aviso lo pone quien llama
void aviso_segmento(uint8_t c) {
  Consola.print(F("[COLOR] Segmento ")); Consola.print(color_nombre(c));
}

// LED de la placa (activo en bajo). Ver el significado junto a T_LED_COLOR_MS.
void actualizar_led() {
  static unsigned long t_led = 0;
  static bool encendido = false;
  static uint8_t pulso = 0;                        // parpadeos ya hechos en el grupo actual
  unsigned long ahora = millis();

  if (t_led_color != 0 && ahora - t_led_color < T_LED_COLOR_MS) {
    encendido = true;                              // se contó un color: encendido fijo
    pulso = 0;
  } else if (!color_sin_datos()) {
    pulso = 0;
    if (ahora - t_led < 500) return;               // todo bien: parpadeo lento
    t_led = ahora;
    encendido = !encendido;
  } else {
    // Código de falla: N parpadeos de 150 ms y una pausa de 1.5 s
    const uint8_t n = causa_color ? causa_color : CAUSA_SIN_MEDICIONES;
    const unsigned long espera = encendido ? 150 : (pulso == 0 ? 1500 : 150);
    if (ahora - t_led < espera) return;
    t_led = ahora;
    if (encendido) {                               // termina un parpadeo
      encendido = false;
      if (++pulso >= n) pulso = 0;                 // grupo completo: viene la pausa larga
    } else {
      encendido = true;
    }
  }
  digitalWrite(LED_PLACA, encendido ? LOW : HIGH);
}

// ============================================================================
// CALIBRACIÓN DEL SENSOR DE COLOR
// ============================================================================

// Empieza (o reinicia) la calibración desde NEGRO. El carro queda detenido.
void cal_iniciar() {
  cal_paso = 0;
  cal_restantes = 0;
  cal_completa = false;
  cal_valida = false;
  color_candidato = COLOR_NINGUNO;
  n_iguales = 0;
  ultimo_contado = COLOR_NINGUNO;
  color_actual = COLOR_NINGUNO;
  estado = EST_CALIBRACION;
  Consola.println(F("[CAL] Calibración del sensor de color: NEGRO, BLANCO, AZUL, ROJO, VERDE."));
  cal_avisar_paso();
}

// 'c' y 'b' del Monitor Serie: detiene el carro y empieza a calibrar (si hay sensor)
void empezar_calibracion(const __FlashStringHelper* sin_sensor) {
  if (!tcs_ok) { Consola.println(sin_sensor); return; }
  detener(EST_IDLE);
#if MODO_SIN_PI
  arranco = false;                 // al terminar la calibración vuelve a arrancar solo
#endif
  cal_iniciar();
}

// Pide tomar la medición del paso actual. false si no corresponde ahora.
bool cal_pedir_medicion() {
  if (estado != EST_CALIBRACION || cal_restantes > 0 || !tcs_ok || color_falla) return false;
  for (uint8_t i = 0; i < 4; i++) cal_suma[i] = 0;
  cal_restantes = N_MUESTRAS_CAL;
  Consola.print(F("[CAL] Midiendo ")); Consola.print(color_nombre(cal_color_paso(cal_paso)));
  Consola.println(F("... no mueva el sensor."));
  return true;
}

// Una medición nueva durante la calibración: se acumula; al juntar N_MUESTRAS_CAL se
// guarda el promedio como referencia del color del paso y se pasa al siguiente.
void cal_muestra() {
  if (cal_restantes == 0) return;                  // esperando la orden de medir
  cal_suma[0] += col_c;
  cal_suma[1] += color_normalizar(col_r, col_c);
  cal_suma[2] += color_normalizar(col_g, col_c);
  cal_suma[3] += color_normalizar(col_b, col_c);
  if (--cal_restantes > 0) return;

  const uint8_t k = cal_paso;
  ref_c[k] = (uint16_t)(cal_suma[0] / N_MUESTRAS_CAL);
  for (uint8_t i = 0; i < 3; i++) {
    uint32_t v = cal_suma[i + 1] / N_MUESTRAS_CAL;
    ref_n[k][i] = (uint16_t)(v > N_MAX ? N_MAX : v);
  }
  Consola.print(F("[CAL] ")); Consola.print(color_nombre(cal_color_paso(k)));
  Consola.print(F(" guardado: ")); imprimir_referencia(k);
  if ((uint32_t)ref_c[k] * 100u >= CUENTA_MAX_COLOR * 95u)
    Consola.println(F("[CAL] AVISO: el sensor está casi saturado. Súbalo un poco o baje la ganancia."));

  // El blanco tiene que verse más claro que el negro; si no, se repite el blanco
  if (k == 1 && ref_c[1] <= ref_c[0]) {
    Consola.println(F("[CAL] El BLANCO salió igual o más oscuro que el NEGRO: repita la medición del BLANCO."));
    cal_avisar_paso();
    return;
  }

  cal_paso++;
  if (cal_paso >= CAL_PASOS) {
    Consola.println(F("[CAL] Calibración completa."));
    cal_valida = true;
    if (cal_guardar()) Consola.println(F("[CAL] Guardada en la flash: se usará en los próximos encendidos."));
    else               Consola.println(F("[CAL] ERROR: no se pudo guardar en la flash (vale solo hasta apagar)."));
    cal_completa = true;
    t_fin_cal = millis();          // después de grabar: la flash tarda unas decenas de ms
    estado = EST_IDLE;
#if MODO_SIN_PI
    Consola.print(F("[CAL] El carro arranca en ")); Consola.print(T_ARRANQUE_MS / 1000);
    Consola.println(F(" s: póngalo sobre la pista."));
#endif
  } else {
    cal_avisar_paso();
  }
}

// Dice por el Monitor Serie qué color hay que medir, con la lectura actual
void cal_avisar_paso() {
  Consola.print(F("[CAL] Paso ")); Consola.print(cal_paso + 1);
  Consola.print(F("/")); Consola.print(CAL_PASOS);
  Consola.print(F(": coloque el sensor sobre ")); Consola.print(color_nombre(cal_color_paso(cal_paso)));
#if MODO_SIN_PI
  Consola.print(F(" y envíe 'm'"));
#else
  Consola.print(F(" y envíe 'm' (o 'Tomar medicion' en la interfaz)"));
#endif
  if (cal_restantes) Consola.print(F(" (midiendo...)"));
  Consola.print(F(" | ahora: C = ")); Consola.print(col_c); Consola.print(' ');
  imprimir_rgb(color_normalizar(col_r, col_c), color_normalizar(col_g, col_c), color_normalizar(col_b, col_c));
  Consola.println();
}

// "r = R g = G b = B" (sin salto de línea)
void imprimir_rgb(uint16_t r, uint16_t g, uint16_t b) {
  Consola.print(F("r = ")); Consola.print(r);
  Consola.print(F(" g = ")); Consola.print(g);
  Consola.print(F(" b = ")); Consola.print(b);
}

// "C = c | r = .. g = .. b = .." de la referencia k de la calibración, con salto de línea
void imprimir_referencia(uint8_t k) {
  Consola.print(F("C = ")); Consola.print(ref_c[k]); Consola.print(F(" | "));
  imprimir_rgb(ref_n[k][0], ref_n[k][1], ref_n[k][2]);
  Consola.println();
}

// ============================================================================
// CALIBRACIÓN EN LA FLASH (librería EEPROM del núcleo Maple)
// ============================================================================

// Dato i de la calibración: 0..CAL_PASOS-1 = ref_c[], después ref_n[][] fila por fila
uint16_t* cal_dato(uint16_t i) {
  if (i < CAL_PASOS) return &ref_c[i];
  i -= CAL_PASOS;
  return &ref_n[i / 3][i % 3];
}

// Suma de verificación de las referencias (detecta datos a medio grabar o corruptos)
uint16_t cal_suma_verif() {
  uint16_t s = 0x5A5A;
  for (uint16_t i = 0; i < N_DATOS_CAL; i++)
    s = (uint16_t)(((s << 1) | (s >> 15)) ^ *cal_dato(i));
  return s;
}

// Lee un valor de la flash; false si no existe o no se pudo leer
bool flash_leer(uint16_t dir, uint16_t *v) {
  return EEPROM.read(dir, v) == EEPROM_OK;
}

// Escribe solo si el valor cambió (cuida la flash: cada página aguanta ~10 000 borrados)
bool flash_escribir(uint16_t dir, uint16_t valor) {
  uint16_t actual;
  if (flash_leer(dir, &actual) && actual == valor) return true;
  return EEPROM.write(dir, valor) == EEPROM_OK;
}

// Graba la calibración. El número mágico se borra primero y se escribe al final: si se
// corta la corriente a mitad de la grabación, al encender no se carga nada a medias.
bool cal_guardar() {
  if (!flash_ok) return false;
  bool ok = flash_escribir(DIR_CAL_MAGICO, 0);
  ok = ok && flash_escribir(DIR_CAL_VERSION, CAL_VERSION);
  for (uint16_t i = 0; ok && i < N_DATOS_CAL; i++)
    ok = flash_escribir(DIR_CAL_DATOS + i, *cal_dato(i));
  ok = ok && flash_escribir(DIR_CAL_SUMA, cal_suma_verif());
  ok = ok && flash_escribir(DIR_CAL_MAGICO, CAL_MAGICO);
  return ok;
}

// Lee la calibración guardada. false si no hay o no es válida (entonces hay que calibrar).
bool cal_cargar() {
  if (!flash_ok) return false;
  uint16_t v;
  if (!flash_leer(DIR_CAL_MAGICO, &v)  || v != CAL_MAGICO)  return false;
  if (!flash_leer(DIR_CAL_VERSION, &v) || v != CAL_VERSION) return false;
  for (uint16_t i = 0; i < N_DATOS_CAL; i++) {
    if (!flash_leer(DIR_CAL_DATOS + i, &v)) return false;
    *cal_dato(i) = v;
  }
  if (!flash_leer(DIR_CAL_SUMA, &v) || v != cal_suma_verif()) return false;
  if (ref_c[1] <= ref_c[0]) return false;          // el BLANCO debe ser más claro que el NEGRO
  return true;
}

// Muestra las 5 referencias por el Monitor Serie
void cal_imprimir_referencias() {
  for (uint8_t k = 0; k < CAL_PASOS; k++) {
    Consola.print(F("[CAL]   ")); Consola.print(color_nombre(cal_color_paso(k)));
    Consola.print(F(": ")); imprimir_referencia(k);
  }
}

// ============================================================================
// COMUNICACIÓN I2C CON LA RASPBERRY PI (protocolo.h v0x07)
// ============================================================================

#if !MODO_SIN_PI
// ISR de I2C: la Pi escribió una trama. Corre con prioridad máxima, así que solo
// valida y encola; el comando se ejecuta en loop.
void i2c_recibir(int cantidad) {
  (void)cantidad;
  uint8_t t[CMD_LEN];
  uint32_t n = 0;
  while (Wire.available()) {
    int b = Wire.read();
    if (n < CMD_LEN) t[n] = (uint8_t)b;
    n++;
  }
  uint8_t seq, cmd;
  if (!cmd_leer(t, n, &seq, &cmd)) return;     // largo o CRC incorrecto: se descarta
  t_ult_trama = millis();                       // cualquier trama válida alimenta el watchdog
  if (cmd == CMD_HEARTBEAT) return;             // no cambia nada más
  uint8_t sig = (uint8_t)((cola_fin + 1) % COLA_LEN);
  if (sig == cola_ini) return;                  // cola llena: la Pi lo reenviará
  cola_seq[cola_fin] = seq;
  cola_cmd[cola_fin] = cmd;
  cola_fin = sig;
}

// ISR de I2C: la Pi lee. Se entrega la última trama de estado ya armada.
void i2c_responder() {
  Wire.write(trama_estado, ST_LEN);
}
#endif

// Misma lógica de comandos que el STM32 simulado de carro_pi.c
void ejecutar_comando(uint8_t seq, uint8_t cmd) {
  // La Pi reenvía con la MISMA SEQ si no vio la confirmación a tiempo: no se ejecuta dos veces
  if (seq == ult_seq) return;

  uint8_t r = RES_OK;
  if (cmd == CMD_STOP) {
    if (estado == EST_CALIBRACION) stop_motors();  // detenido ya; la calibración sigue
    else detener(EST_IDLE);                     // siempre se ejecuta, en cualquier estado
  }
  else if (cmd == CMD_START) {
    if (estado_en_movimiento(estado))  r = RES_OK;            // ya estaba en marcha
    else if (estado != EST_IDLE)       r = RES_ERR_ESTADO;    // FALLA_COM: requiere STOP
    else if (!cfg_color || !cfg_bif)   r = RES_ERR_SIN_CONFIG;
    else {
      count_red = count_green = count_blue = 0;
      banderas_fijas &= (uint8_t)~BAN_COM_PERDIDA;
      arrancar();
    }
  }
  else if (cmd_es_vel(cmd) || cmd_es_pid(cmd)) {   // velocidad y PID: solo detenido
    if (estado_en_movimiento(estado)) r = RES_ERR_ESTADO;
    else if (cmd_es_pid(cmd)) r = pid_comando(cmd);
    else {
      vel_nivel = vel_nivel_de_cmd(cmd);
      aplicar_nivel_vel();
      cfg_guardar();
    }
  }
  else if (cmd_es_color(cmd) || cmd_es_bif(cmd) || cmd_es_inter(cmd)) {   // detenido o calibrando
    if (!detenido_o_calibrando()) r = RES_ERR_ESTADO;
    else {
      if (cmd_es_color(cmd))    cfg_color = cmd;
      else if (cmd_es_bif(cmd)) cfg_bif = cmd;
      else                      lado_inter = (cmd == CMD_INTER_DERECHA) ? +1 : -1;
      cfg_guardar();
    }
  }
  else if (cmd == CMD_CAL_MEDIR) {
    if (!cal_pedir_medicion()) r = RES_ERR_ESTADO;      // no calibrando, ya midiendo o sin sensor
  }
  else if (cmd == CMD_CAL_REINICIAR) {
    if (detenido_o_calibrando() && tcs_ok) cal_iniciar();
    else r = RES_ERR_ESTADO;
  }
  else {
    r = RES_ERR_DESCONOCIDO;
  }

  ult_seq = seq;
  ult_resultado = r;
  publicar_estado();                            // la Pi ve la confirmación en su siguiente lectura
}

// Arma la trama de estado de ST_LEN bytes (25 en v0x06) y la deja lista para la ISR de I2C
void publicar_estado() {
  estado_t e;
  e.version       = PROTO_VERSION;
  e.pub_cnt       = ++pub_cnt;
  e.ult_seq       = ult_seq;
  e.ult_resultado = ult_resultado;
  e.estado        = estado;
  e.banderas      = (uint8_t)(banderas_fijas
                    | (linea_perdida() ? BAN_LINEA_PERDIDA : 0)
                    | ((tcs_ok && !color_falla) ? 0 : BAN_SENSOR_COLOR_FALLA)
                    | (cal_restantes ? BAN_CAL_MIDIENDO : 0)
                    | (pid_activo ? BAN_PID_ACTIVO : 0)
                    | ((pid_activo && pid_centrando && estado == EST_RUN) ? BAN_PID_CENTRANDO : 0)
                    | (lado_inter > 0 ? BAN_INTER_DERECHA : 0));
  e.cfg_color     = cfg_color;
  e.cfg_bif       = cfg_bif;
  e.color         = (estado == EST_CALIBRACION) ? cal_color_paso(cal_paso) : color_actual;
  e.cuenta_r      = count_red;
  e.cuenta_g      = count_green;
  e.cuenta_b      = count_blue;
  e.ir            = ir_bits();                  // lo que ven los 5 IR (bit0 = S1 ... bit4 = S5)
  e.vel_nivel     = vel_nivel;
  e.kp            = pid_kp;
  e.ki            = pid_ki;
  e.kd            = pid_kd;

  uint8_t b[ST_LEN];
  estado_codificar(&e, b);
  noInterrupts();                               // que la Pi no lea una trama a medio copiar
  for (uint8_t i = 0; i < ST_LEN; i++) trama_estado[i] = b[i];
  interrupts();
}

// Pasa a RUN y calcula la primera salida: si el carro está quieto sobre la línea
// ningún pin cambia, así que no habría interrupción que lo arranque.
// Cada recorrido empieza a velocidad normal y sin acciones pendientes.
void arrancar() {
  noInterrupts();
  cancelar_acciones();
  t_ult_s3 = millis();                            // se arranca sobre la línea
  ultimo_lado = 0;
  t_sin_linea = 0;
  ext_desde_centro = false;
  ignorar_segmentos = 0;
  colores_vuelta = 0;                             // cada recorrido empieza con los 3 colores
  bif_armada = true;
  t_dos_ramas = 0;
  t_una_rama = 0;
  bif_es_union = false;
  union_pendiente = false;
  t_bloqueo_bif = 0;                              // cada recorrido empieza sin bloqueo
  t_bif_posible = 0;
  lado_post_bif = 0;
  estado = EST_RUN;
  ISR_Linea();
  interrupts();
}

// Cambia de estado ANTES de parar los motores: si entra ISR_Linea en medio, ya no los mueve.
// También cancela el freno, el retroceso o la bifurcación en curso.
void detener(uint8_t nuevo_estado) {
  noInterrupts();
  estado = nuevo_estado;
  cancelar_acciones();
  temporizador_parar(TIM_ACCION);
  temporizador_parar(TIM_BIF);
  stop_motors();
  interrupts();
}

// Velocidad normal, sin velocidad rápida (ni pendiente), sin cruce de tape y sin puente.
// La llaman arrancar y detener, con las interrupciones apagadas.
void cancelar_acciones() {
  vel_avance = vel_normal();
  ticks_rapido = 0;
  rapido_pendiente = false;
  tape_fase = 0;
  tape_cruzado = false;
  puente = false;
  inter_fase = 0;                                 // sin maniobra de intersección pendiente
  inter_armada = true;
  t_ult_inter = 0;                                // cada recorrido empieza sin tiempo muerto
}

// Carro quieto en IDLE o calibrando: se acepta configuración de colores y bifurcación
bool detenido_o_calibrando() {
  return estado == EST_IDLE || estado == EST_CALIBRACION;
}

// Los 5 IR en un byte para la Pi: bit0 = S1 ... bit4 = S5, 1 = ese sensor ve la línea
uint8_t ir_bits() {
  return (uint8_t)((leer_s1() == LINEA ? 0x01 : 0) |                // con USAR_S1 0 siempre 0
                   (digitalRead(IR_S2) == LINEA ? 0x02 : 0) |
                   (digitalRead(IR_S3) == LINEA ? 0x04 : 0) |
                   (digitalRead(IR_S4) == LINEA ? 0x08 : 0) |
                   (leer_s5() == LINEA ? 0x10 : 0));   // con USAR_S5 0 siempre 0
}

bool linea_perdida() {
  return ir_bits() == 0;
}

// Cantidad de sensores que ven la línea
uint8_t contar_bits(uint8_t ir) {
  uint8_t n = 0;
  for (; ir; ir &= (uint8_t)(ir - 1)) n++;
  return n;
}

// Error del seguidor: promedio de los pesos (PESO_IR) de los sensores que ven la línea.
// S1 = -2000 ... S5 = +2000; p. ej. S3+S4 = +500. Sin línea devuelve 0 (no se usa así).
int32_t error_linea(uint8_t ir) {
  int32_t suma = 0;
  uint8_t n = 0;
  for (uint8_t i = 0; i < IR_N; i++) if (ir & (1u << i)) { suma += PESO_IR[i]; n++; }
  return n ? suma / n : 0;
}

// true si las dos líneas del bus están en alto con pull-down interno activo, es decir,
// si hay resistencias pull-up externas. Sin ellas no se debe llamar a begin().
bool bus_con_pullups(int pin_scl, int pin_sda) {
  pinMode(pin_scl, INPUT_PULLDOWN);
  pinMode(pin_sda, INPUT_PULLDOWN);
  delay(1);
  bool ok = digitalRead(pin_scl) == HIGH && digitalRead(pin_sda) == HIGH;
  pinMode(pin_scl, INPUT);
  pinMode(pin_sda, INPUT);
  return ok;
}

// ============================================================================
// NIVELES DE VELOCIDAD Y PID
// ============================================================================

uint16_t vel_normal() {                          // VEL_BASE * % del nivel
  return limitar_pwm((uint32_t)VEL_BASE * vel_nivel_pct(vel_nivel) / 100u);
}
uint16_t vel_rapida() {                          // acción "cambio de velocidad": 1.5 x
  return limitar_pwm((uint32_t)vel_normal() * 3u / 2u);
}
void aplicar_nivel_vel() {
  noInterrupts();
  vel_avance = ticks_rapido ? vel_rapida() : vel_normal();
  ISR_Linea();                                   // aplica la velocidad nueva ya
  interrupts();
  Consola.print(F("[VEL] Nivel ")); Consola.print(vel_nivel);
  Consola.print(F(" = ")); Consola.print(vel_nivel_pct(vel_nivel)); Consola.println(F(" %"));
}

// Sale del giro en el lugar y empieza a avanzar:
//  - sin I vieja y SIN derivada vieja: el historial del giro (e de 1500-2500) haría que D
//    empuje hacia afuera de la curva justo al salir
//  - marca t_fin_curva para la salida lenta (PCT_SALIDA_CURVA)
void pid_terminar_curva(int32_t e) {
  pid_reiniciar(e);
  pid_e = e;
  pid_u = (int32_t)pid_kp * e / (int32_t)PID_ESCALA_KP;
  t_fin_curva = marca_tiempo(millis());
}

// PID desde cero con el error e: sin girar en el lugar, sin I y con el historial de D = e
void pid_reiniciar(int32_t e) {
  pid_centrando = false;
  pid_i  = 0;
  pid_ef = e;
  for (uint8_t i = 0; i < N_DERIV; i++) pid_hist[i] = e;
  pid_hi = 0;
}

// Girando en el lugar: ¿ya se puede volver a avanzar? Sí si la línea quedó centrada o si
// pasó al otro lado (esto último solo si algún sensor la ve: hay_linea).
bool pid_curva_terminada(int32_t e, bool hay_linea) {
  return abs32(e) <= E_CENTRADO || (hay_linea && (e > 0) != (pid_e > 0));
}

// Retroceso siguiendo la línea (lo llama ISR_Linea en EST_ACT_REVERSA). Lógica invertida
// respecto de avanzar: la rueda del lado de la línea va más rápido hacia atrás.
void reversa_seguir() {
  const uint8_t ir = ir_bits();
  if (ir) rev_e = error_linea(ir);             // sin línea: mantiene la última corrección
  const int32_t e = rev_e;
  const int32_t v = VEL_REVERSA;
  const int32_t u = (int32_t)KP_REVERSA * e / (int32_t)PID_ESCALA_KP;
  const int32_t izq = limitar(v - u, 0, PWM_MAX);   // avanzando sería v + u y v - u
  const int32_t der = limitar(v + u, 0, PWM_MAX);
  set_motors(-izq, -der, e == 0 ? ST_REV_RECTO : e > 0 ? ST_REV_DER : ST_REV_IZQ);
}

// Seguimiento con PID (lo llama ISR_Linea en RUN, fuera de bifurcación/tape/mancha).
// Recalcula una vez por tick de 5 ms (pid_toca); entre ticks reaplica la última salida.
// Si antes los motores los manejaba otra regla (arranque, tape, bifurcación...), empieza
// de cero: sin I acumulado ni derivada vieja.
void pid_seguir(uint8_t ir) {
  const char* st = (const char*)motor_state;
  bool venia = (st == ST_PID || st == ST_PID_C_IZQ || st == ST_PID_C_DER);
  if (!venia || pid_toca) {
    pid_toca = false;
    pid_calcular(ir, !venia);
  } else if (pid_centrando && ir) {
    // Girando en el lugar la línea cruza rápido: revisar el centrado en cada cambio de
    // sensor, sin esperar al tick. Sale al quedar centrada o si ya pasó al otro lado.
    const int32_t e = error_linea(ir);
    if (pid_curva_terminada(e, true)) pid_terminar_curva(e);
  }
  int32_t v = vel_avance;
  if (t_fin_curva != 0 && millis() - t_fin_curva < T_SALIDA_CURVA_MS)
    v = v * PCT_SALIDA_CURVA / 100;            // recién salió de una curva: más lento para enderezar
  const int32_t u = pid_u;
  if (pid_centrando) {
    // Curva: girar en el lugar hacia la línea hasta que quede centrada
    const int32_t m = limitar(abs32(u), VEL_GIRO_MIN, VEL_GIRO_MAX);
    if (pid_e > 0) { ultimo_lado = +1; set_motors(m, -m, ST_PID_C_DER); }
    else           { ultimo_lado = -1; set_motors(-m, m, ST_PID_C_IZQ); }
  } else {
    int32_t izq = v + u, der = v - u;
#if INVERTIR_RUEDA_INTERIOR
    // Línea en S4/S5 (e > 0): girar a la derecha con la rueda derecha en reversa.
    // Línea en S1/S2 (e < 0): girar a la izquierda con la rueda izquierda en reversa.
    if      (pid_e >=  E_INVERTIR) der = -VEL_INV_CORR;
    else if (pid_e <= -E_INVERTIR) izq = -VEL_INV_CORR;
    const int32_t minimo = -VEL_INV_CORR;
#else
    const int32_t minimo = 0;                  // sin reversa: la rueda interior baja hasta 0
#endif
    set_motors(limitar(izq, minimo, PWM_MAX), limitar(der, minimo, PWM_MAX), ST_PID);
  }
}

void pid_calcular(uint8_t ir, bool reiniciar) {
  const unsigned long ahora = millis();
  int32_t e;
  if (ir) {
    e = error_linea(ir);
    pid_t_linea = ahora;
  } else if (!reiniciar && ahora - pid_t_linea < T_HUECO_MS) {
    e = pid_e;                                   // la cinta pasa entre dos sensores
  } else {
    e = (pid_e > 0) ? E_PERDIDA : (pid_e < 0) ? -E_PERDIDA : 0;   // perdida: hacia el último lado
  }

  if (reiniciar) pid_reiniciar(e);

  // Curva: girar en el lugar desde E_CURVA hasta E_CENTRADO (histéresis)
  if (!pid_centrando && abs32(e) >= E_CURVA) {
    pid_centrando = true;
  } else if (pid_centrando && pid_curva_terminada(e, ir != 0)) {
    pid_terminar_curva(e);                       // centrada (o ya pasó al otro lado)
  }

  // D: e filtrado (paso bajo) y cambio en los últimos N_DERIV ticks
  pid_ef += (e - pid_ef) / 4;
  const int32_t ef_viejo = pid_hist[pid_hi];
  pid_hist[pid_hi] = pid_ef;
  pid_hi = (uint8_t)((pid_hi + 1) % N_DERIV);
  const int32_t d = pid_ef - ef_viejo;

  // I: solo avanzando; con tope, y se descarga cuando la línea está centrada
  if (!pid_centrando) {
    pid_i += e;
    if (e == 0) pid_i -= pid_i / 8;
    if (pid_i >  I_MAX) pid_i =  I_MAX;
    if (pid_i < -I_MAX) pid_i = -I_MAX;
  }

  pid_e = e;
  pid_u = (int32_t)pid_kp * e / (int32_t)PID_ESCALA_KP
        + (int32_t)pid_ki * pid_i / (int32_t)PID_ESCALA_KI
        + (int32_t)pid_kd * d / (int32_t)PID_ESCALA_KD;
}

// Comandos CMD_PID_* (de la Pi o del Monitor Serie). Devuelve RES_OK o RES_ERR_ESTADO.
uint8_t pid_comando(uint8_t cmd) {
  int32_t kp = pid_kp, ki = pid_ki, kd = pid_kd;
  switch (cmd) {
    case CMD_PID_KP_MAS:   kp += PID_PASO_KP; break;
    case CMD_PID_KP_MENOS: kp -= PID_PASO_KP; break;
    case CMD_PID_KI_MAS:   ki += PID_PASO_KI; break;
    case CMD_PID_KI_MENOS: ki -= PID_PASO_KI; break;
    case CMD_PID_KD_MAS:   kd += PID_PASO_KD; break;
    case CMD_PID_KD_MENOS: kd -= PID_PASO_KD; break;
    case CMD_PID_FABRICA:  kp = PID_KP_FABRICA; ki = PID_KI_FABRICA; kd = PID_KD_FABRICA; break;
    case CMD_PID_ACTIVAR:    pid_activo = true;  break;
    case CMD_PID_DESACTIVAR: pid_activo = false; break;
    case CMD_PID_GUARDAR:                       // ya se guarda solo; esto fuerza otra grabación
      if (estado_en_movimiento(estado)) return RES_ERR_ESTADO;   // grabar frena el programa
      cfg_guardar();
      return RES_OK;
    default: return RES_ERR_DESCONOCIDO;
  }
  kp = limitar(kp, 0, PID_MAX_KP);
  ki = limitar(ki, 0, PID_MAX_KI);
  kd = limitar(kd, 0, PID_MAX_KD);
  noInterrupts();
  pid_kp = (uint16_t)kp; pid_ki = (uint16_t)ki; pid_kd = (uint16_t)kd;
  if (cmd == CMD_PID_ACTIVAR || cmd == CMD_PID_DESACTIVAR) ISR_Linea();   // cambia ya
  interrupts();
  pid_imprimir();
  cfg_guardar();                                 // Kp/Ki/Kd y PID activo quedan en la flash
  return RES_OK;
}

bool pid_cargar() {
#if !GUARDAR_CONFIG_EN_STM32
  return false;                                  // Kp/Ki/Kd los manda la Raspberry
#endif
  if (!flash_ok) return false;
  uint16_t m, kp, ki, kd;
  if (!flash_leer(DIR_PID_MAGICO, &m) || m != PID_MAGICO) return false;
  if (!flash_leer(DIR_PID_MAGICO + 1, &kp) || !flash_leer(DIR_PID_MAGICO + 2, &ki) ||
      !flash_leer(DIR_PID_MAGICO + 3, &kd)) return false;
  if (kp > PID_MAX_KP || ki > PID_MAX_KI || kd > PID_MAX_KD) return false;
  pid_kp = kp; pid_ki = ki; pid_kd = kd;
  return true;
}

// Graba TODA la configuración: colores, bifurcación, nivel de velocidad, PID activo y
// Kp/Ki/Kd. flash_escribir solo graba lo que cambió, así que llamarla seguido no gasta
// la flash. No graba con el carro en movimiento: si la flash tiene que borrar una
// página, el programa se frena unas decenas de ms.
bool cfg_guardar() {
#if !GUARDAR_CONFIG_EN_STM32
  return false;                                  // la guarda la Raspberry, no la flash
#endif
  if (!flash_ok || estado_en_movimiento(estado)) return false;
  bool ok = flash_escribir(DIR_CFG_MAGICO + 1, cfg_color);
  ok = ok && flash_escribir(DIR_CFG_MAGICO + 2, cfg_bif);
  ok = ok && flash_escribir(DIR_CFG_MAGICO + 3, vel_nivel);
  ok = ok && flash_escribir(DIR_CFG_MAGICO + 4, pid_activo ? 1 : 0);
  ok = ok && flash_escribir(DIR_CFG_MAGICO + 5, lado_inter > 0 ? 1 : 0);
  ok = ok && flash_escribir(DIR_CFG_MAGICO, CFG_MAGICO);
  ok = ok && flash_escribir(DIR_PID_MAGICO + 1, pid_kp);
  ok = ok && flash_escribir(DIR_PID_MAGICO + 2, pid_ki);
  ok = ok && flash_escribir(DIR_PID_MAGICO + 3, pid_kd);
  ok = ok && flash_escribir(DIR_PID_MAGICO, PID_MAGICO);
  Consola.println(ok ? F("[CONFIG] Guardada en la flash.") : F("[CONFIG] ERROR: no se pudo guardar en la flash."));
  return ok;
}

// Carga la configuración guardada. Cada valor se revisa por separado: uno inválido se
// deja como estaba (sin configurar o el de fábrica). false si no hay nada guardado.
bool cfg_cargar() {
#if !GUARDAR_CONFIG_EN_STM32
  return false;                                  // la manda la Raspberry al conectarse
#endif
  if (!flash_ok) return false;
  uint16_t m, v;
  if (!flash_leer(DIR_CFG_MAGICO, &m) || m != CFG_MAGICO) return false;
  if (flash_leer(DIR_CFG_MAGICO + 1, &v) && v <= 0xFF && cmd_es_color((uint8_t)v))     cfg_color = (uint8_t)v;
  if (flash_leer(DIR_CFG_MAGICO + 2, &v) && v <= 0xFF && cmd_es_bif((uint8_t)v))       cfg_bif = (uint8_t)v;
  if (flash_leer(DIR_CFG_MAGICO + 3, &v) && v <= 0xFF && vel_nivel_valido((uint8_t)v)) vel_nivel = (uint8_t)v;
  if (flash_leer(DIR_CFG_MAGICO + 4, &v) && v <= 1) pid_activo = (v != 0);
  if (flash_leer(DIR_CFG_MAGICO + 5, &v) && v <= 1) lado_inter = v ? +1 : -1;
  return true;
}

void pid_imprimir() {
  Consola.print(F("[PID] ")); Consola.print(pid_activo ? F("ACTIVO") : F("desactivado"));
  Consola.print(F(" | Kp = ")); imprimir_fijo(pid_kp, PID_ESCALA_KP);
  Consola.print(F(" | Ki = ")); imprimir_fijo(pid_ki, PID_ESCALA_KI);
  Consola.print(F(" | Kd = ")); imprimir_fijo(pid_kd, PID_ESCALA_KD);
  Consola.println();
}

// Valor entero en centésimas (escala 100) o milésimas (1000) como decimal: 800 -> "8.00"
void imprimir_fijo(uint16_t v, uint16_t escala) {
  Consola.print(v / escala); Consola.print('.');
  for (uint16_t d = escala / 10; d > 1 && v % escala < d; d /= 10) Consola.print('0');
  Consola.print(v % escala);
}

// ============================================================================
// MOTORES
// ============================================================================

void stop_motors() {
  set_motors(0, 0, "DETENIDO");
}

void set_motors(int32_t izq, int32_t der, const char* state) {
  drive_motor(IN1, IN2, izq);   // motor izquierdo
  drive_motor(IN3, IN4, der);   // motor derecho
  vel_izq = izq;
  vel_der = der;
  motor_state = state;
}

// Maneja un motor con un pin PWM y un pin digital de dirección.
// v > 0: adelante -> dir LOW,  PWM = v
// v < 0: reversa  -> dir HIGH, PWM = PWM_MAX - |v|
//        (en la parte alta del PWM ambos pines quedan en HIGH = freno)
// v = 0: ambos en LOW -> freno
void drive_motor(int pin_pwm, int pin_dir, int32_t v) {
  uint32_t m = (uint32_t)abs32(v);
  if (m > PWM_MAX) m = PWM_MAX;

  if (v >= 0) {
    digitalWrite(pin_dir, LOW);
    pwmWrite(pin_pwm, m);
  } else {
    digitalWrite(pin_dir, HIGH);
    pwmWrite(pin_pwm, PWM_MAX - m);
  }
}
