/* =============================================================================
 * carro_pi.cpp  -  Interfaz de consola + maestro I2C   (Raspberry Pi -> STM32)
 * -----------------------------------------------------------------------------
 * Archivos necesarios en la Pi:  carro_pi.cpp  y  protocolo.h  (misma carpeta)
 *
 * Preparar la Pi (una sola vez):
 *   sudo raspi-config  -> Interface Options -> I2C -> Enable
 *   En /boot/firmware/config.txt:  dtparam=i2c_arm_baudrate=100000
 *   sudo usermod -aG i2c $USER   (cerrar sesion y volver a entrar)
 *   Comprobar cableado:  i2cdetect -y 1   (debe aparecer 42)
 *
 * Compilar:
 *   g++ -std=c++17 -Wall -Wextra -O2 -o carro_pi carro_pi.cpp
 *
 * Ejecutar:
 *   ./carro_pi                    interfaz con el STM32 (/dev/i2c-1, 0x42)
 *   ./carro_pi --bus /dev/i2c-N   usar otro bus I2C
 *   ./carro_pi --config RUTA      otro archivo de configuracion
 *                                 (por defecto: carro_config.txt junto al ejecutable)
 *
 * Teclas: flechas = mover, Enter = elegir, Esc = volver, q = salir (envia STOP)
 *        (en la pantalla del PID, Enter se puede mantener/repetir para varios pasos)
 *        m = tomar medicion (solo en la pantalla de calibracion)
 *        + / - = subir / bajar un nivel de velocidad (en cualquier pantalla)
 *
 * Calibracion del sensor de color (SETTINGS > Calibrar sensor de color):
 *   La Pi solo guia al usuario y envia CMD_CAL_REINICIAR / CMD_CAL_MEDIR. La
 *   medicion, las referencias y la grabacion en flash las hace el STM32. Pasos:
 *   NEGRO, BLANCO, AZUL, ROJO, VERDE (cal_color_paso() en protocolo.h); en
 *   EST_CALIBRACION el campo ST_COLOR dice que color toca medir y la bandera
 *   BAN_CAL_MIDIENDO indica que el STM32 esta promediando las muestras.
 *
 * Sensores IR (protocolo v0x04): la trama de estado trae ST_IR con los 5 sensores
 *   del seguidor (bit0 = S1 izquierda ... bit4 = S5 derecha). La pantalla los muestra
 *   en la linea "Sensores IR" ([#] verde = ve la linea). El STM32 tiene que tener
 *   el mismo protocolo.h (v0x04); si no, sale "VERSION INCOMPATIBLE".
 *
 * Velocidad (protocolo v0x05): SETTINGS > Ajustar velocidad, o las teclas + y -.
 *   9 niveles (CMD_VEL_1..CMD_VEL_9), del 60 % al 140 % de la velocidad base del
 *   STM32; el nivel 5 es el 100 %. Solo se puede cambiar con el carro detenido.
 *   La trama de estado trae el nivel activo (ST_VEL). Si el STM32 se reinicia, la Pi
 *   le vuelve a mandar el nivel elegido.
 *
 * PID (protocolo v0x06): SETTINGS > Ajustar PID. Sube/baja Kp, Ki y Kd de a un paso
 *   (PID_PASO_KP/KI/KD), vuelve a los valores de fabrica, los guarda en la flash del
 *   STM32 y activa/desactiva el PID. Todo se hace solo con el carro detenido.
 *   Los valores viven en el STM32: la trama de
 *   estado trae Kp, Ki, Kd (ST_KP/ST_KI/ST_KD) y las banderas BAN_PID_ACTIVO y
 *   BAN_PID_CENTRANDO (girando en el lugar en una curva). Si el STM32 se reinicia,
 *   vuelve a los valores guardados en su flash. El STM32 debe tener protocolo v0x06.
 *
 * Interseccion (protocolo v0x07): SETTINGS > Lado de giro en intersecciones. Elige si en
 *   una interseccion (sensor aparte en PB9 del STM32) el carro gira a la izquierda o a la
 *   derecha (CMD_INTER_IZQUIERDA / CMD_INTER_DERECHA). El lado activo viaja en la bandera
 *   BAN_INTER_DERECHA y se guarda en carro_config.txt como el resto.
 *
 * Configuracion (enunciado): con el carro en marcha (desde START hasta STOP) no se
 *   puede cambiar ninguna configuracion: el menu SETTINGS no se abre, las teclas + y -
 *   no cambian la velocidad y se muestra un mensaje de error. El STM32 tambien rechaza
 *   los comandos de configuracion en movimiento (RES_ERR_ESTADO).
 *
 * CONFIGURACION GUARDADA EN LA RASPBERRY (carro_config.txt):
 *   La Pi guarda colores, bifurcacion, nivel de velocidad, PID activo/desactivado y
 *   Kp, Ki, Kd en un archivo de texto, apenas el STM32 confirma cada cambio. Al
 *   conectarse (y despues de cualquier reinicio del STM32) la Pi compara lo que tiene
 *   el STM32 con el archivo y le manda, de a un comando, lo que no coincida:
 *   colores, bifurcacion, velocidad, PID activo, y Kp/Ki/Kd con pasos +/- (el
 *   protocolo no tiene "fijar valor"). Solo lo hace con el carro detenido.
 *   La Pi manda: si alguien cambia algo desde el Monitor Serie del STM32, la Pi lo
 *   vuelve a poner como dice el archivo.
 *   Si el archivo no existe (primera vez), se toma lo que tenga el STM32 y se crea.
 *   La calibracion del sensor de color NO va en el archivo: sigue en el STM32.
 *
 * Diseno: un solo hilo. Cada 20 ms se lee la trama de estado, se envian los
 * comandos pendientes y, si no se envio nada en 100 ms, un HEARTBEAT. Si la
 * interfaz se cuelga, los heartbeats se detienen y el STM32 para el carro en
 * 500 ms (no hace falta un watchdog aparte entre hilos).
 *
 * Clases:
 *   BusI2C      acceso a /dev/i2c-N (se cierra solo en el destructor)
 *   Mensajes    linea de avisos / errores que ve el usuario
 *   Enlace      protocolo: estado, envio con confirmacion, heartbeat
 *   Terminal    modo crudo de la consola (se restaura en el destructor)
 *   Teclado     decodifica flechas, Enter, Esc y q
 *   Interfaz    menus y dibujo de la pantalla
 *   Aplicacion  bucle principal
 * ===========================================================================*/
#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <limits.h>

extern "C" {
#include "protocolo.h"
}

namespace {

/* ---- Parametros de la Pi ------------------------------------------------ */
constexpr uint64_t    PERIODO_TICK_MS   = 20;   /* lectura de estado + envios               */
constexpr uint64_t    T_CONFIRMACION_MS = 60;   /* espera de LAST_SEQ antes de reenviar      */
constexpr int         MAX_ENVIOS        = 4;    /* 1 envio + 3 reenvios                      */
constexpr uint64_t    T_ENLACE_CAIDO_MS = 500;  /* sin lecturas validas -> SIN CONEXION      */
constexpr uint64_t    T_ESC_MS          = 30;   /* espera para distinguir Esc de una flecha  */
constexpr int         PUB_IGUALES_MAX   = 5;    /* PUB_CNT congelado 5 lecturas -> degradado */
constexpr std::size_t COLA_MAX          = 8;    /* comandos en espera                        */
constexpr uint64_t    PERIODO_DIBUJO_MS = 100;  /* refresco de pantalla                      */
constexpr uint64_t    T_CAL_MOVER_MS    = 1000; /* calibracion: tras cambiar de paso, tiempo
                                                   minimo antes de aceptar otra medicion, para
                                                   que un Enter o una m de mas no mida el
                                                   color siguiente sin mover el sensor       */

constexpr int         SYNC_FALLOS_MAX   = 3;    /* comandos de restauracion rechazados seguidos
                                                   -> se deja de restaurar (aviso en pantalla) */

/* ---- Configuracion guardada en la Raspberry ------------------------------ */
struct ConfigCarro {
    uint8_t  color = 0;          /* CMD_COL_* */
    uint8_t  bif   = 0;          /* CMD_BIF_* */
    uint8_t  vel   = 0;          /* 1..VEL_NIVELES */
    bool     pidActivo = true;
    uint16_t kp = 0, ki = 0, kd = 0;   /* mismas escalas que protocolo.h */
    uint8_t  inter = CMD_INTER_IZQUIERDA;   /* CMD_INTER_* (opcional en el archivo) */
};

/* Lado de la interseccion que tiene el STM32 segun la trama de estado */
uint8_t interDeEstado(const estado_t& e)
{
    return (e.banderas & BAN_INTER_DERECHA) ? CMD_INTER_DERECHA : CMD_INTER_IZQUIERDA;
}

/* Valor de PID valido: dentro de 0..max y multiplo del paso (si no, la restauracion con
 * pasos +/- nunca llegaria exacto). Se redondea al paso mas cercano. */
uint16_t pidAjustar(long v, unsigned paso, unsigned max)
{
    if (v < 0) v = 0;
    if (v > static_cast<long>(max)) v = static_cast<long>(max);
    long r = ((v + static_cast<long>(paso) / 2) / static_cast<long>(paso)) * static_cast<long>(paso);
    if (r > static_cast<long>(max)) r -= static_cast<long>(paso);
    return static_cast<uint16_t>(r);
}

/* v cabe en un byte y pasa la validacion de protocolo.h (cmd_es_color, cmd_es_bif, ...) */
bool byteValido(long v, int (*valido)(uint8_t))
{
    return v >= 0 && v <= 0xFF && valido(static_cast<uint8_t>(v));
}

/* Lee el archivo "clave = valor". Tiene que traer los 7 datos y todos validos; si no,
 * devuelve false (y la Pi toma la configuracion del STM32 y reescribe el archivo).
 * "interseccion" es opcional (archivos de antes de v0x07): si falta, queda izquierda. */
bool cargarConfig(const std::string& ruta, ConfigCarro& c)
{
    FILE* f = std::fopen(ruta.c_str(), "r");
    if (!f) return false;
    ConfigCarro n;
    unsigned leidos = 0;               /* bit por campo */
    char linea[160];
    while (std::fgets(linea, sizeof linea, f)) {
        char clave[32];
        long v;
        if (linea[0] == '#') continue;
        if (std::sscanf(linea, " %31[^= \t] = %li", clave, &v) != 2) continue;
        const std::string k = clave;
        if (k == "colores" && byteValido(v, cmd_es_color)) {
            n.color = static_cast<uint8_t>(v); leidos |= 1u;
        } else if (k == "bifurcacion" && byteValido(v, cmd_es_bif)) {
            n.bif = static_cast<uint8_t>(v); leidos |= 2u;
        } else if (k == "velocidad" && byteValido(v, vel_nivel_valido)) {
            n.vel = static_cast<uint8_t>(v); leidos |= 4u;
        } else if (k == "pid_activo" && (v == 0 || v == 1)) {
            n.pidActivo = (v == 1); leidos |= 8u;
        } else if (k == "kp") {
            n.kp = pidAjustar(v, PID_PASO_KP, PID_MAX_KP); leidos |= 16u;
        } else if (k == "ki") {
            n.ki = pidAjustar(v, PID_PASO_KI, PID_MAX_KI); leidos |= 32u;
        } else if (k == "kd") {
            n.kd = pidAjustar(v, PID_PASO_KD, PID_MAX_KD); leidos |= 64u;
        } else if (k == "interseccion" && byteValido(v, cmd_es_inter)) {
            n.inter = static_cast<uint8_t>(v);
        }
    }
    std::fclose(f);
    if (leidos != 0x7Fu) return false;
    c = n;
    return true;
}

/* Escribe el archivo de forma segura: primero un .tmp y despues rename (si se corta la
 * corriente a mitad, queda el archivo anterior entero). */
bool guardarConfig(const std::string& ruta, const ConfigCarro& c)
{
    const std::string tmp = ruta + ".tmp";
    FILE* f = std::fopen(tmp.c_str(), "w");
    if (!f) return false;
    std::fprintf(f, "# Configuracion del carro seguidor de linea (la escribe carro_pi).\n");
    std::fprintf(f, "# Se puede editar a mano con carro_pi cerrado. Kp y Kd en centesimas, Ki en milesimas.\n");
    std::fprintf(f, "colores     = 0x%02X   # %s\n", c.color, cmd_nombre(c.color));
    std::fprintf(f, "bifurcacion = 0x%02X   # %s\n", c.bif, cmd_nombre(c.bif));
    std::fprintf(f, "velocidad   = %u      # nivel 1..%u (%u %%)\n", static_cast<unsigned>(c.vel),
                 static_cast<unsigned>(VEL_NIVELES), static_cast<unsigned>(vel_nivel_pct(c.vel)));
    std::fprintf(f, "pid_activo  = %u\n", c.pidActivo ? 1u : 0u);
    std::fprintf(f, "kp          = %u\n", static_cast<unsigned>(c.kp));
    std::fprintf(f, "ki          = %u\n", static_cast<unsigned>(c.ki));
    std::fprintf(f, "kd          = %u\n", static_cast<unsigned>(c.kd));
    std::fprintf(f, "interseccion = 0x%02X  # %s\n", c.inter, cmd_nombre(c.inter));
    bool ok = std::fflush(f) == 0 && ::fsync(::fileno(f)) == 0;
    ok = (std::fclose(f) == 0) && ok;
    if (!ok || std::rename(tmp.c_str(), ruta.c_str()) != 0) {
        const int e = errno;
        std::remove(tmp.c_str());
        errno = e;
        return false;
    }
    return true;
}

const char* const MSG_ERR_MOVIMIENTO =
    "ERROR: no se puede configurar con el carro en movimiento. Presione STOP primero.";

/* ---- Colores de la terminal (macros para poder concatenar literales) ---- */
#define FIN     "\033[K\r\n"      /* borra el resto de la linea y salta */
#define VERDE_T "\033[32m"
#define AMAR_T  "\033[33m"
#define ROJO_T  "\033[31m"
#define AZUL_T  "\033[34m"
#define NEGR_T  "\033[1m"
#define NORM_T  "\033[0m"

void escribirStdout(const std::string& s)
{
    if (::write(STDOUT_FILENO, s.data(), s.size()) < 0) { }
}

/* Indice 0..CAL_PASOS-1 del paso de calibracion que corresponde a un color
 * (el STM32 lo publica en ST_COLOR mientras esta en EST_CALIBRACION); -1 si no es un paso */
int calPaso(uint8_t color)
{
    for (unsigned k = 0; k < CAL_PASOS; k++)
        if (cal_color_paso(static_cast<uint8_t>(k)) == color) return static_cast<int>(k);
    return -1;
}

/* Color de terminal para escribir el nombre de un color */
const char* colorTerm(uint8_t c)
{
    switch (c) {
    case COLOR_ROJO:   return ROJO_T;
    case COLOR_VERDE:  return VERDE_T;
    case COLOR_AZUL:   return AZUL_T;
    case COLOR_BLANCO: return NEGR_T;
    default:           return "";
    }
}

/* ============================================================================
 * 1. TIEMPO (steady_clock = CLOCK_MONOTONIC: no salta si la Pi ajusta la hora)
 * ==========================================================================*/
namespace reloj {

uint64_t ahoraMs()
{
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

void dormirMs(unsigned ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

}  // namespace reloj

/* ============================================================================
 * 2. BUS I2C (i2c-dev)
 *    escribir() = una transaccion START|0x42+W|datos|STOP
 *    leer()     = una transaccion START|0x42+R|datos|STOP   (sin repeated-start)
 * ==========================================================================*/
class BusI2C {
public:
    BusI2C() = default;
    ~BusI2C() { cerrar(); }
    BusI2C(const BusI2C&) = delete;
    BusI2C& operator=(const BusI2C&) = delete;

    bool abrir(const std::string& dev)
    {
        fd_ = ::open(dev.c_str(), O_RDWR);
        if (fd_ < 0) return false;
        if (::ioctl(fd_, I2C_SLAVE, I2C_DIR_STM32) < 0) {
            int e = errno;
            cerrar();
            errno = e;
            return false;
        }
        return true;
    }

    void cerrar()
    {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }

    /* true si se transfirieron exactamente n bytes; si no, errno indica la causa */
    bool escribir(const uint8_t* b, std::size_t n)
    {
        ssize_t r = ::write(fd_, b, n);
        if (r == static_cast<ssize_t>(n)) return true;
        if (r >= 0) errno = EIO;
        return false;
    }

    bool leer(uint8_t* b, std::size_t n)
    {
        ssize_t r = ::read(fd_, b, n);
        if (r == static_cast<ssize_t>(n)) return true;
        if (r >= 0) errno = EIO;
        return false;
    }

    static const char* explicarErrno(int e)
    {
        switch (e) {
        case ENOENT:    return "no existe el bus: habilita I2C con raspi-config";
        case EACCES:    return "sin permiso: agrega tu usuario al grupo i2c o usa sudo";
        case ENXIO:
        case EREMOTEIO: return "el STM32 no respondio (NACK): revisa 0x42, SDA/SCL/GND y que el firmware corra";
        case ETIMEDOUT: return "tiempo agotado: bus bloqueado o clock stretching muy largo";
        case EIO:       return "error de E/S en el bus";
        case EAGAIN:    return "bus ocupado, reintentar";
        default:        return std::strerror(e);
        }
    }

private:
    int fd_ = -1;
};

/* ============================================================================
 * 3. MENSAJES PARA LA INTERFAZ
 * ==========================================================================*/
class Mensajes {
public:
    void poner(bool esError, const char* fmt, ...) __attribute__((format(printf, 3, 4)))
    {
        char tmp[200];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(tmp, sizeof tmp, fmt, ap);
        va_end(ap);
        texto_ = tmp;
        error_ = esError;
        redibujar_ = true;
    }

    const std::string& texto() const { return texto_; }
    bool esError() const { return error_; }

    void pedirRedibujo() { redibujar_ = true; }
    bool tomarRedibujo()
    {
        bool r = redibujar_;
        redibujar_ = false;
        return r;
    }

private:
    std::string texto_;
    bool error_ = false;
    bool redibujar_ = true;
};

/* ============================================================================
 * 4. ENLACE: lectura de estado, envio con confirmacion, heartbeat
 * ==========================================================================*/
class Enlace {
public:
    Enlace(BusI2C& bus, Mensajes& msg) : bus_(bus), msg_(msg) {}

    /* Archivo de configuracion y valores de fabrica (si el archivo no existe y el STM32
     * no tiene colores/bifurcacion). Devuelve true si se cargo el archivo. */
    bool usarConfig(const std::string& ruta, const ConfigCarro& defecto)
    {
        rutaCfg_ = ruta;
        cfg_ = defecto;
        cfgDeArchivo_ = cargarConfig(ruta, cfg_);
        return cfgDeArchivo_;
    }

    void tick(uint64_t now);
    int  nivel(uint64_t now) const;     /* 2 = OK, 1 = DEGRADADO, 0 = SIN CONEXION */

    /* Acciones del usuario */
    void pedirStart();
    void pedirStop();
    void pedirConfig(uint8_t cmd);
    void pedirCalibracion(uint8_t cmd);  /* CMD_CAL_REINICIAR o CMD_CAL_MEDIR */
    void pedirVelocidad(uint8_t niv);    /* 1..VEL_NIVELES; solo detenido */
    void cambiarVelocidad(int delta);    /* +1 / -1 nivel (teclas + y -) */
    void pedirPid(uint8_t cmd);          /* CMD_PID_*; solo detenido */
    void enviarStopAlSalir();

    /* Consultas para la pantalla */
    const estado_t& estado() const { return st_; }
    bool     sincronizado() const { return sincronizado_; }
    bool     versionMala() const { return versionMala_; }
    bool     startBloqueado() const { return startBloqueado_; }
    const char* ultimaCausa() const { return ultCausa_; }
    const std::string& rutaConfig() const { return rutaCfg_; }
    bool     aplicandoConfig() const { return pendSync_ || comandoSync() != 0; }
    bool     restauracionPausada() const { return syncPausada_; }

    /* Desde START hasta STOP (incluye START enviado sin confirmar): no se configura nada */
    bool enMarcha() const
    {
        return estado_en_movimiento(st_.estado) || (startBloqueado_ && st_.estado == EST_IDLE);
    }

private:
    uint8_t seqSiguiente();
    void encolar(uint8_t cmd);
    void quitarDeCola(uint8_t cmd);
    bool enCurso(uint8_t cmd) const;    /* esperando confirmacion o en la cola */
    void avisarPasoCal(const char* prefijo, uint8_t color);
    void avisosCalibracion(const estado_t& antes, const estado_t& e);
    void registrarError(uint64_t now, const char* causa)
    {
        tUltErr_ = now;
        ultCausa_ = causa;
    }
    bool puedeConfigurar(const char* queNoSeHizo, bool exigirIdle);
    void avisarRechazo(uint8_t res, const char* que, const char* nota);
    void enviarPendiente(uint64_t now);
    void iniciarEnvio(uint8_t cmd, uint64_t now);
    void comandoConfirmado(uint8_t res);
    void comandoSinConfirmar();
    void procesarEstado(const estado_t& e, uint64_t now);
    uint8_t comandoSync() const;        /* proximo comando para igualar el STM32 al archivo (0 = nada) */
    void syncResultado(bool ok, uint8_t cmd, const char* causa);
    void guardarCfg();                  /* escribe cfg_ en el archivo (avisa si falla) */

    BusI2C&   bus_;
    Mensajes& msg_;

    estado_t st_{};                     /* ultima trama de estado valida              */
    bool     sincronizado_ = false;     /* ya se leyo al menos una trama valida       */
    bool     versionMala_ = false;
    uint64_t tUltOk_ = 0, tUltErr_ = 0, tUltEnvio_ = 0;
    const char* ultCausa_ = "";        /* motivo del ultimo error, para la pantalla  */
    int      pubIguales_ = 0;
    uint8_t  sigSeq_ = 0;

    bool     pendActivo_ = false;       /* comando esperando confirmacion             */
    uint8_t  pendCmd_ = 0, pendSeq_ = 0;
    std::array<uint8_t, CMD_LEN> pendTrama_{};
    uint64_t pendT_ = 0;
    int      pendEnvios_ = 0;

    std::vector<uint8_t> cola_;
    bool     stopPedido_ = false;       /* STOP no pasa por la cola: tiene prioridad   */

    ConfigCarro cfg_{};                 /* configuracion guardada en la Raspberry      */
    std::string rutaCfg_;
    bool     cfgDeArchivo_ = false;     /* cfg_ salio del archivo (si no, se toma del STM32) */
    bool     cfgLista_ = false;         /* ya se sabe que configuracion imponer        */
    bool     pendSync_ = false;         /* el comando pendiente es de restauracion     */
    int      syncFallos_ = 0;
    bool     syncPausada_ = false;
    int      syncPasos_ = 0;            /* comandos de restauracion enviados en esta tanda */
    uint8_t  velDeseada_ = 0;           /* ultimo nivel pedido (para sumar varias +/- seguidas) */
    bool     startBloqueado_ = false;   /* START elegido: no se puede repetir hasta STOP */
    uint64_t tCalPaso_ = 0;             /* cuando cambio el paso de calibracion        */
};

uint8_t Enlace::seqSiguiente()
{
    uint8_t s = sigSeq_;
    sigSeq_ = static_cast<uint8_t>(s >= 255u ? 1u : s + 1u);   /* 1..255, el 0 se salta */
    return s;
}

void Enlace::encolar(uint8_t cmd)
{
    if (std::find(cola_.begin(), cola_.end(), cmd) != cola_.end()) return;   /* ya estaba */
    if (cola_.size() < COLA_MAX) cola_.push_back(cmd);
}

void Enlace::quitarDeCola(uint8_t cmd)
{
    cola_.erase(std::remove(cola_.begin(), cola_.end(), cmd), cola_.end());
}

bool Enlace::enCurso(uint8_t cmd) const
{
    return (pendActivo_ && pendCmd_ == cmd) ||
           std::find(cola_.begin(), cola_.end(), cmd) != cola_.end();
}

/* "<prefijo> Paso k/5: coloque el sensor sobre <COLOR> ..." */
void Enlace::avisarPasoCal(const char* prefijo, uint8_t color)
{
    msg_.poner(false, "%sPaso %d/%u: coloque el sensor sobre %s y elija \"Tomar medicion\" (o m).",
               prefijo, calPaso(color) + 1, static_cast<unsigned>(CAL_PASOS), color_nombre(color));
}

/* Avisos al usuario segun como cambio la calibracion entre dos tramas de estado.
 * El STM32 no publica el resultado de cada medicion: se deduce del paso (ST_COLOR)
 * y de la bandera BAN_CAL_MIDIENDO. */
void Enlace::avisosCalibracion(const estado_t& a, const estado_t& e)
{
    const bool calA = a.estado == EST_CALIBRACION;
    const bool calE = e.estado == EST_CALIBRACION;
    if (calE && (!calA || a.color != e.color)) tCalPaso_ = reloj::ahoraMs();

    if (!calA && calE) {                         /* empezo (por la Pi, por el Monitor Serie o al encender) */
        avisarPasoCal("Calibracion iniciada. ", e.color);
    } else if (calA && e.estado == EST_IDLE) {   /* el STM32 termino los 5 pasos */
        msg_.poner(false, "Calibracion completa: el STM32 la guarda en su flash y ya clasifica "
                          "ROJO, VERDE y AZUL con ella.");
    } else if (calA && calE) {
        const int pa = calPaso(a.color), pe = calPaso(e.color);
        const bool midiendoA = (a.banderas & BAN_CAL_MIDIENDO) != 0;
        const bool midiendoE = (e.banderas & BAN_CAL_MIDIENDO) != 0;
        if (pe == pa + 1) {                      /* paso anterior medido y guardado */
            char pre[48];
            std::snprintf(pre, sizeof pre, "%s medido. ", color_nombre(a.color));
            avisarPasoCal(pre, e.color);
        } else if (pe == 0 && pa > 0) {
            avisarPasoCal("Calibracion reiniciada. ", e.color);
        } else if (pe == pa && midiendoA && !midiendoE) {   /* termino de medir pero no avanzo */
            if (e.banderas & BAN_SENSOR_COLOR_FALLA)
                msg_.poner(true, "ERROR: medicion cancelada, el sensor de color no responde. "
                                 "Revise el sensor y vuelva a medir %s.", color_nombre(e.color));
            else if (e.color == COLOR_BLANCO)
                msg_.poner(true, "ERROR: el BLANCO salio igual o mas oscuro que el NEGRO. "
                                 "Revise que el sensor este sobre el blanco y vuelva a medir.");
            else
                msg_.poner(true, "ERROR: la medicion de %s no se completo; vuelva a medir.",
                           color_nombre(e.color));
        }
    }
}

void Enlace::guardarCfg()
{
    if (guardarConfig(rutaCfg_, cfg_)) {
        cfgDeArchivo_ = true;
    } else {
        msg_.poner(true, "ERROR: no se pudo guardar la configuracion en %s (%s).",
                   rutaCfg_.c_str(), std::strerror(errno));
    }
}

/* Proximo comando para que el STM32 quede igual que el archivo, de a uno por vez.
 * Solo con el carro detenido (IDLE o calibrando): en movimiento el STM32 los rechaza. */
uint8_t Enlace::comandoSync() const
{
    if (!cfgLista_ || syncPausada_ || versionMala_ || stopPedido_ || startBloqueado_) return 0;
    if (st_.estado != EST_IDLE && st_.estado != EST_CALIBRACION) return 0;

    if (cmd_es_color(cfg_.color) && st_.cfg_color != cfg_.color) return cfg_.color;
    if (cmd_es_bif(cfg_.bif) && st_.cfg_bif != cfg_.bif)       return cfg_.bif;
    if (cmd_es_inter(cfg_.inter) && interDeEstado(st_) != cfg_.inter) return cfg_.inter;
    if (vel_nivel_valido(cfg_.vel) && st_.vel_nivel != cfg_.vel) return vel_cmd(cfg_.vel);

    const bool activo = (st_.banderas & BAN_PID_ACTIVO) != 0;
    if (activo != cfg_.pidActivo) return cfg_.pidActivo ? CMD_PID_ACTIVAR : CMD_PID_DESACTIVAR;

    /* Kp, Ki y Kd: el protocolo solo tiene +/- un paso; solo si falta al menos un paso.
     * Los comandos van de a pares: KP_MAS, KP_MENOS, KI_MAS, KI_MENOS, KD_MAS, KD_MENOS */
    const int dif[3]  = { cfg_.kp - st_.kp, cfg_.ki - st_.ki, cfg_.kd - st_.kd };
    const int paso[3] = { PID_PASO_KP, PID_PASO_KI, PID_PASO_KD };
    for (int i = 0; i < 3; i++) {
        if (dif[i] >=  paso[i]) return static_cast<uint8_t>(CMD_PID_KP_MAS + 2 * i);
        if (dif[i] <= -paso[i]) return static_cast<uint8_t>(CMD_PID_KP_MENOS + 2 * i);
    }
    return 0;
}

/* Resultado de un comando de restauracion: si el STM32 rechaza varios seguidos, se deja
 * de insistir (si no, quedaria mandando lo mismo para siempre) */
void Enlace::syncResultado(bool ok, uint8_t cmd, const char* causa)
{
    pendSync_ = false;
    if (ok) {
        syncFallos_ = 0;
        return;
    }
    if (++syncFallos_ >= SYNC_FALLOS_MAX) {
        syncPausada_ = true;
        msg_.poner(true, "ERROR: el STM32 no acepta la configuracion guardada (%s: %s). "
                         "Cambie la configuracion desde SETTINGS para reintentar.", cmd_nombre(cmd), causa);
    }
}

void Enlace::enviarPendiente(uint64_t now)
{
    pendEnvios_++;
    pendT_ = now;
    tUltEnvio_ = now;
    if (!bus_.escribir(pendTrama_.data(), pendTrama_.size()))
        registrarError(now, BusI2C::explicarErrno(errno));
}

void Enlace::iniciarEnvio(uint8_t cmd, uint64_t now)
{
    pendSync_ = false;                       /* quien restaura lo vuelve a marcar */
    pendCmd_ = cmd;
    pendSeq_ = seqSiguiente();
    cmd_armar(pendTrama_.data(), pendSeq_, cmd);
    pendEnvios_ = 0;
    pendActivo_ = true;
    enviarPendiente(now);
}

void Enlace::comandoConfirmado(uint8_t res)
{
    const uint8_t c = pendCmd_;
    pendActivo_ = false;

    if (pendSync_) {                             /* restauracion: sin mensajes por cada paso */
        syncResultado(res == RES_OK, c, resultado_nombre(res));
        return;
    }
    if (res == RES_OK && c != CMD_START && c != CMD_STOP) {
        syncPausada_ = false;                    /* un cambio del usuario rehabilita la restauracion */
        syncFallos_ = 0;
    }

    if (c == CMD_START) {
        if (res == RES_OK) {
            msg_.poner(false, "START confirmado: el carro esta en marcha.");
        } else {
            startBloqueado_ = false;
            if (res == RES_ERR_SIN_CONFIG)
                msg_.poner(true, "ERROR: START rechazado, falta configurar colores o bifurcacion.");
            else if (res == RES_ERR_ESTADO)
                msg_.poner(true, "ERROR: START rechazado: el carro esta en %s, presione STOP primero.",
                           estado_nombre(st_.estado));
            else
                msg_.poner(true, "ERROR: START rechazado (%s).", resultado_nombre(res));
        }
    } else if (c == CMD_STOP) {
        msg_.poner(false, "STOP confirmado: carro detenido.");
    } else if (cmd_es_color(c) || cmd_es_bif(c) || cmd_es_inter(c)) {
        if (res == RES_OK) {
            if (cmd_es_color(c))    cfg_.color = c;
            else if (cmd_es_bif(c)) cfg_.bif = c;
            else                    cfg_.inter = c;
            msg_.poner(false, "Configuracion aplicada y guardada en la Raspberry: %s (0x%02X).",
                       cmd_nombre(c), c);
            guardarCfg();
        } else {
            avisarRechazo(res, "configuracion rechazada", "");
        }
    } else if (cmd_es_vel(c)) {
        const uint8_t n = vel_nivel_de_cmd(c);
        if (res == RES_OK) {
            cfg_.vel = n;
            msg_.poner(false, "Velocidad aplicada y guardada: nivel %u/%u (%u %% de la base).",
                       static_cast<unsigned>(n), static_cast<unsigned>(VEL_NIVELES),
                       static_cast<unsigned>(vel_nivel_pct(n)));
            guardarCfg();
        } else {
            velDeseada_ = cfg_.vel;              /* volver al nivel guardado */
            avisarRechazo(res, "velocidad rechazada", " El firmware del STM32 debe ser v0x05 o mas nuevo.");
        }
    } else if (cmd_es_pid(c)) {
        if (res == RES_OK) {
            /* st_ es la trama que confirmo el comando: ya trae los valores nuevos */
            cfg_.pidActivo = (st_.banderas & BAN_PID_ACTIVO) != 0;
            cfg_.kp = st_.kp;
            cfg_.ki = st_.ki;
            cfg_.kd = st_.kd;
            if (c == CMD_PID_GUARDAR)
                msg_.poner(false, "PID guardado en la Raspberry (%s).", rutaCfg_.c_str());
            else if (c == CMD_PID_ACTIVAR || c == CMD_PID_DESACTIVAR)
                msg_.poner(false, "PID %s y guardado.", c == CMD_PID_ACTIVAR ? "ACTIVADO" : "DESACTIVADO (correcciones de antes)");
            else
                msg_.poner(false, "PID: %s aplicado y guardado en la Raspberry.", cmd_nombre(c));
            guardarCfg();
        } else {
            avisarRechazo(res, "PID rechazado", " El firmware del STM32 debe ser v0x06.");
        }
    } else if (c == CMD_CAL_REINICIAR) {
        if (res == RES_OK)
            avisarPasoCal("Calibracion iniciada desde NEGRO. ", st_.color);
        else
            msg_.poner(true, "ERROR: el STM32 no pudo iniciar la calibracion (el carro debe estar "
                             "detenido y el sensor de color debe responder).");
    } else if (c == CMD_CAL_MEDIR) {
        if (res == RES_OK)
            msg_.poner(false, "Midiendo %s... no mueva el sensor.", color_nombre(st_.color));
        else
            msg_.poner(true, "ERROR: el STM32 no tomo la medicion (no esta calibrando, ya estaba "
                             "midiendo o el sensor de color no responde).");
    }
}

/* Configuracion rechazada por el STM32: en movimiento, el aviso de siempre; si no, la causa */
void Enlace::avisarRechazo(uint8_t res, const char* que, const char* nota)
{
    if (res == RES_ERR_ESTADO) msg_.poner(true, "%s", MSG_ERR_MOVIMIENTO);
    else                       msg_.poner(true, "ERROR: %s (%s).%s", que, resultado_nombre(res), nota);
}

void Enlace::comandoSinConfirmar()
{
    const uint8_t c = pendCmd_;
    pendActivo_ = false;
    if (pendSync_) {
        syncResultado(false, c, "sin confirmacion");
        return;
    }
    msg_.poner(true, "ERROR: el STM32 no confirmo %s tras %d intentos.", cmd_nombre(c), MAX_ENVIOS);
    if (c == CMD_START) startBloqueado_ = false;
    if (c == CMD_STOP)  stopPedido_ = true;      /* STOP se sigue intentando siempre */
}

void Enlace::procesarEstado(const estado_t& e, uint64_t now)
{
    const bool primera = !sincronizado_;

    if (!primera) {
        pubIguales_ = (e.pub_cnt == st_.pub_cnt) ? pubIguales_ + 1 : 0;

        /* Reinicio del STM32: pierde la config o LAST_SEQ vuelve a 0 */
        if ((st_.cfg_color && !e.cfg_color) || (st_.ult_seq && !e.ult_seq)) {
            msg_.poner(true, "AVISO: se detecto un reinicio del STM32; se le vuelve a enviar la "
                             "configuracion guardada en la Raspberry.");
            startBloqueado_ = false;
            syncPausada_ = false;           /* reintentar la restauracion completa */
            syncFallos_ = 0;
        } else {
            avisosCalibracion(st_, e);
        }
    }

    st_ = e;
    tUltOk_ = now;
    versionMala_ = false;

    if (primera) {
        sincronizado_ = true;
        sigSeq_ = static_cast<uint8_t>(e.ult_seq >= 255u ? 1u : e.ult_seq + 1u);
        if (!cfgDeArchivo_) {
            /* Sin archivo (primera vez): se toma lo que tenga el STM32 y se crea el archivo.
             * Colores y bifurcacion sin configurar en el STM32: quedan los de fabrica. */
            if (cmd_es_color(e.cfg_color))     cfg_.color = e.cfg_color;
            if (cmd_es_bif(e.cfg_bif))         cfg_.bif = e.cfg_bif;
            cfg_.inter = interDeEstado(e);
            if (vel_nivel_valido(e.vel_nivel)) cfg_.vel = e.vel_nivel;
            cfg_.pidActivo = (e.banderas & BAN_PID_ACTIVO) != 0;
            cfg_.kp = pidAjustar(e.kp, PID_PASO_KP, PID_MAX_KP);
            cfg_.ki = pidAjustar(e.ki, PID_PASO_KI, PID_MAX_KI);
            cfg_.kd = pidAjustar(e.kd, PID_PASO_KD, PID_MAX_KD);
            guardarCfg();
        }
        cfgLista_ = true;
        velDeseada_ = cfg_.vel;
        if (estado_en_movimiento(e.estado)) {
            stopPedido_ = true;
            msg_.poner(true, "AVISO: el carro ya se movia al conectar; se envia STOP por seguridad.");
        } else if (e.estado == EST_CALIBRACION) {
            avisarPasoCal("El STM32 esta calibrando el sensor de color. ", e.color);
        } else {
            msg_.poner(false, "Comunicacion establecida con el STM32.");
        }
    }
}

void Enlace::tick(uint64_t now)
{
    std::array<uint8_t, ST_LEN> b{};
    bool leido = false;

    /* 1) Leer la trama de estado */
    if (bus_.leer(b.data(), b.size())) {
        estado_t e{};
        int r = estado_decodificar(b.data(), &e);
        if (r == DEC_OK) {
            procesarEstado(e, now);
            leido = true;
        } else {
            registrarError(now, r == DEC_ERR_VERSION ? "version de protocolo distinta en el STM32"
                                                     : "trama de estado con CRC incorrecto");
            if (r == DEC_ERR_VERSION) versionMala_ = true;
        }
    } else {
        registrarError(now, BusI2C::explicarErrno(errno));
    }

    /* 2) Envios: STOP primero, luego confirmacion del pendiente, luego la cola */
    if (stopPedido_) {
        stopPedido_ = false;
        pendActivo_ = false;                 /* cancela cualquier otro envio en curso */
        quitarDeCola(CMD_START);
        iniciarEnvio(CMD_STOP, now);
    } else if (pendActivo_) {
        if (leido && st_.ult_seq == pendSeq_) {
            comandoConfirmado(st_.ult_resultado);
        } else if (now - pendT_ >= T_CONFIRMACION_MS) {
            if (pendEnvios_ < MAX_ENVIOS) enviarPendiente(now);   /* misma SEQ */
            else                          comandoSinConfirmar();
        }
    } else if (!cola_.empty() && sincronizado_) {
        uint8_t c = cola_.front();
        cola_.erase(cola_.begin());
        iniciarEnvio(c, now);
    } else if (sincronizado_ && leido) {
        /* Nada del usuario pendiente: igualar el STM32 a la configuracion guardada */
        const uint8_t c = comandoSync();
        if (c) {
            iniciarEnvio(c, now);
            pendSync_ = true;
            syncPasos_++;
        } else if (syncPasos_ > 0) {
            msg_.poner(false, "Configuracion guardada en la Raspberry aplicada al STM32 (%d comandos).",
                       syncPasos_);
            syncPasos_ = 0;
        }
    }

    /* 3) HEARTBEAT si no se envio nada en 100 ms (no espera confirmacion) */
    if (now - tUltEnvio_ >= T_HEARTBEAT_MS) {
        std::array<uint8_t, CMD_LEN> t{};
        cmd_armar(t.data(), 0, CMD_HEARTBEAT);
        if (!bus_.escribir(t.data(), t.size())) registrarError(now, BusI2C::explicarErrno(errno));
        tUltEnvio_ = now;
    }
}

int Enlace::nivel(uint64_t now) const
{
    if (!sincronizado_ || versionMala_ || now - tUltOk_ > T_ENLACE_CAIDO_MS) return 0;
    if (now - tUltOk_ > 3u * PERIODO_TICK_MS || now - tUltErr_ < 1000u ||
        pubIguales_ >= PUB_IGUALES_MAX)
        return 1;
    return 2;
}

void Enlace::pedirStart()
{
    const uint64_t now = reloj::ahoraMs();
    if (startBloqueado_) {
        msg_.poner(true, "ERROR: START ya fue elegido. Presione STOP antes de volver a iniciar.");
    } else if (versionMala_) {
        msg_.poner(true, "ERROR: version de firmware incompatible; START bloqueado.");
    } else if (nivel(now) == 0) {
        msg_.poner(true, "ERROR: sin comunicacion con el STM32; no se puede enviar START.");
    } else if (st_.estado == EST_CALIBRACION) {
        msg_.poner(true, "ERROR: el sensor de color se esta calibrando; termine la calibracion "
                         "(SETTINGS > Calibrar sensor de color) antes de START.");
    } else {
        startBloqueado_ = true;
        encolar(CMD_START);
        msg_.poner(false, "Enviando START...");
    }
}

void Enlace::pedirStop()
{
    stopPedido_ = true;
    startBloqueado_ = false;
    msg_.poner(false, "Enviando STOP...");
}

/* Revisa si ahora se puede mandar configuracion al STM32; si no, avisa y devuelve false
 * (no se envia nada).
 *   queNoSeHizo: final del aviso sin conexion ("no se cambio la velocidad", ...)
 *   exigirIdle:  ademas rechaza los estados detenidos que no son IDLE ni calibracion
 *                (FALLA_COM): colores, bifurcacion y calibracion los necesitan */
bool Enlace::puedeConfigurar(const char* queNoSeHizo, bool exigirIdle)
{
    if (nivel(reloj::ahoraMs()) == 0) {
        msg_.poner(true, "ERROR: sin comunicacion con el STM32; %s.", queNoSeHizo);
        return false;
    }
    if (enMarcha()) {
        msg_.poner(true, "%s", MSG_ERR_MOVIMIENTO);
        return false;
    }
    if (exigirIdle && st_.estado != EST_IDLE && st_.estado != EST_CALIBRACION) {
        msg_.poner(true, "ERROR: el carro esta en %s. Presione STOP para volver a IDLE.",
                   estado_nombre(st_.estado));
        return false;
    }
    return true;
}

void Enlace::pedirConfig(uint8_t cmd)
{
    if (!puedeConfigurar("no se envio la configuracion", true)) return;
    encolar(cmd);
    msg_.poner(false, "Enviando configuracion %s (0x%02X)...", cmd_nombre(cmd), cmd);
}

void Enlace::pedirCalibracion(uint8_t cmd)
{
    const uint64_t now = reloj::ahoraMs();
    const bool calibrando = st_.estado == EST_CALIBRACION;

    if (!puedeConfigurar("no se puede calibrar", true)) {
        /* ya avisado */
    } else if (st_.banderas & BAN_SENSOR_COLOR_FALLA) {
        msg_.poner(true, "ERROR: el sensor de color no responde; revise sus conexiones antes de calibrar.");
    } else if (cmd == CMD_CAL_MEDIR && !calibrando) {
        msg_.poner(true, "ERROR: primero elija \"Iniciar calibracion\".");
    } else if (cmd == CMD_CAL_MEDIR && ((st_.banderas & BAN_CAL_MIDIENDO) || enCurso(CMD_CAL_MEDIR))) {
        msg_.poner(false, "Ya se esta midiendo %s: espere y no mueva el sensor.", color_nombre(st_.color));
    } else if (cmd == CMD_CAL_MEDIR && now - tCalPaso_ < T_CAL_MOVER_MS) {
        msg_.poner(true, "Espere: primero coloque el sensor sobre %s y luego elija \"Tomar medicion\".",
                   color_nombre(st_.color));
    } else if (enCurso(cmd)) {
        /* ya enviado, esperando la confirmacion: no repetir */
    } else {
        encolar(cmd);
        if (cmd == CMD_CAL_MEDIR)
            msg_.poner(false, "Enviando orden de medir %s...", color_nombre(st_.color));
        else
            msg_.poner(false, "Enviando %s...", calibrando ? "reinicio de la calibracion"
                                                           : "inicio de la calibracion");
    }
}

void Enlace::pedirVelocidad(uint8_t niv)
{
    if (!vel_nivel_valido(niv)) return;
    if (!puedeConfigurar("no se cambio la velocidad", false)) return;
    /* Solo el ultimo nivel pedido importa: se descartan los que esperan en la cola */
    for (uint8_t c = CMD_VEL_PRIMERO; c <= CMD_VEL_ULTIMO; c++) quitarDeCola(c);
    velDeseada_ = niv;
    if (st_.vel_nivel == niv && !(pendActivo_ && cmd_es_vel(pendCmd_))) {
        msg_.poner(false, "La velocidad ya esta en el nivel %u (%u %%).",
                   static_cast<unsigned>(niv), static_cast<unsigned>(vel_nivel_pct(niv)));
        return;
    }
    encolar(vel_cmd(niv));
    msg_.poner(false, "Enviando velocidad: nivel %u (%u %% de la base)...",
               static_cast<unsigned>(niv), static_cast<unsigned>(vel_nivel_pct(niv)));
}

void Enlace::cambiarVelocidad(int delta)
{
    if (enMarcha()) {
        msg_.poner(true, "%s", MSG_ERR_MOVIMIENTO);      /* + y - tampoco en marcha */
        return;
    }
    /* Se parte del ultimo nivel pedido, para que varias pulsaciones seguidas se sumen */
    int n = vel_nivel_valido(velDeseada_) ? velDeseada_ : st_.vel_nivel;
    if (!vel_nivel_valido(static_cast<uint8_t>(n))) n = VEL_NIVEL_DEFECTO;
    n += delta;
    if (n < 1 || n > static_cast<int>(VEL_NIVELES)) {
        msg_.poner(false, "La velocidad ya esta en el nivel %s (%d).",
                   delta > 0 ? "maximo" : "minimo", n - delta);
        return;
    }
    pedirVelocidad(static_cast<uint8_t>(n));
}

void Enlace::pedirPid(uint8_t cmd)
{
    if (!cmd_es_pid(cmd)) return;
    if (!puedeConfigurar("no se cambio el PID", false)) return;
    /* Los +/- se pueden repetir (cada uno es un paso): no se descartan los repetidos */
    if (cola_.size() >= COLA_MAX) {
        msg_.poner(true, "Espere: hay varios comandos en camino al STM32.");
        return;
    }
    cola_.push_back(cmd);
    msg_.poner(false, "Enviando %s...", cmd_nombre(cmd));
}

void Enlace::enviarStopAlSalir()
{
    for (int i = 0; i < 3; i++) {                /* STOP es idempotente: 3 envios */
        std::array<uint8_t, CMD_LEN> t{};
        cmd_armar(t.data(), seqSiguiente(), CMD_STOP);
        bus_.escribir(t.data(), t.size());
        reloj::dormirMs(20);
    }
}

/* ============================================================================
 * 5. TERMINAL Y TECLADO
 * ==========================================================================*/
volatile std::sig_atomic_t g_senal = 0;

void manejadorSenal(int s) { g_senal = s; }     /* solo levanta la bandera */

class Terminal {
public:
    Terminal() = default;
    ~Terminal() { restaurar(); }
    Terminal(const Terminal&) = delete;
    Terminal& operator=(const Terminal&) = delete;

    void modoCrudo()
    {
        if (!::isatty(STDIN_FILENO)) return;
        if (::tcgetattr(STDIN_FILENO, &original_) != 0) return;
        termios t = original_;
        t.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));   /* sin buffer de linea ni eco */
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 0;
        ::tcsetattr(STDIN_FILENO, TCSANOW, &t);
        modificada_ = true;
    }

    void restaurar()
    {
        if (modificada_) {
            ::tcsetattr(STDIN_FILENO, TCSANOW, &original_);
            modificada_ = false;
            escribirStdout("\033[?25h\n");               /* volver a mostrar el cursor */
        }
    }

private:
    termios original_{};
    bool    modificada_ = false;
};

enum class Tecla { Nada, Arriba, Abajo, Enter, Esc, Salir, Medir, Mas, Menos };

class Teclado {
public:
    void leer()
    {
        uint8_t tmp[32];
        ssize_t r = ::read(STDIN_FILENO, tmp, sizeof tmp);
        if (r == 0) { cerrado_ = true; return; }
        if (r < 0) return;
        for (ssize_t i = 0; i < r && buf_.size() < MAX_BUF; i++) buf_.push_back(tmp[i]);
        tUlt_ = reloj::ahoraMs();
    }

    /* Saca una tecla del buffer; varias teclas en un mismo read() no se pierden */
    Tecla siguiente(uint64_t now)
    {
        if (buf_.empty()) return Tecla::Nada;
        const uint8_t c = buf_[0];
        const std::size_t n = buf_.size();

        if (c == 27) {
            if (n >= 3 && (buf_[1] == '[' || buf_[1] == 'O')) {
                uint8_t f = buf_[2];
                consumir(3);
                if (f == 'A') return Tecla::Arriba;
                if (f == 'B') return Tecla::Abajo;
                return Tecla::Nada;                       /* otra flecha o tecla especial */
            }
            if (n == 1 || (n == 2 && (buf_[1] == '[' || buf_[1] == 'O'))) {
                if (now - tUlt_ < T_ESC_MS) return Tecla::Nada;   /* puede ser una flecha partida */
                consumir(n);
                return Tecla::Esc;
            }
            consumir(1);
            return Tecla::Esc;
        }
        consumir(1);
        if (c == '\r' || c == '\n') return Tecla::Enter;
        if (c == 'q' || c == 'Q')   return Tecla::Salir;
        if (c == 'w' || c == 'W')   return Tecla::Arriba;     /* alternativa si la terminal falla */
        if (c == 's' || c == 'S')   return Tecla::Abajo;
        if (c == 'm' || c == 'M')   return Tecla::Medir;      /* atajo de "Tomar medicion" */
        if (c == '+' || c == '=')   return Tecla::Mas;        /* '=' es la misma tecla sin Shift */
        if (c == '-' || c == '_')   return Tecla::Menos;
        return Tecla::Nada;
    }

    bool hayPendientes() const { return !buf_.empty(); }
    bool cerrado() const { return cerrado_; }

private:
    void consumir(std::size_t n) { buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(n)); }

    static constexpr std::size_t MAX_BUF = 64;
    std::vector<uint8_t> buf_;
    uint64_t tUlt_ = 0;              /* cuando llego el ultimo byte */
    bool     cerrado_ = false;
};

/* ============================================================================
 * 6. MENUS Y PANTALLA
 * ==========================================================================*/

/* Opciones de la pantalla SETTINGS > Ajustar PID, en orden */
struct OpcionPid { uint8_t cmd; const char* texto; };
const OpcionPid OPC_PID[] = {
    { CMD_PID_KP_MAS,    "Kp  +" },
    { CMD_PID_KP_MENOS,  "Kp  -" },
    { CMD_PID_KI_MAS,    "Ki  +" },
    { CMD_PID_KI_MENOS,  "Ki  -" },
    { CMD_PID_KD_MAS,    "Kd  +" },
    { CMD_PID_KD_MENOS,  "Kd  -" },
    { CMD_PID_FABRICA,   "Volver a los valores de fabrica" },
    { CMD_PID_GUARDAR,   "Guardar en la Raspberry (ya se guarda solo con cada cambio)" },
    { CMD_PID_ACTIVAR,   "Activar / desactivar el PID" },   /* manda el que corresponda */
};
constexpr std::size_t N_OPC_PID = sizeof(OPC_PID) / sizeof(OPC_PID[0]);

/* "8.00" (centesimas) / "0.004" (milesimas) */
std::string pidValor(uint16_t v, unsigned escala)
{
    char t[16];
    if (escala == 1000u) std::snprintf(t, sizeof t, "%u.%03u", v / 1000u, v % 1000u);
    else                 std::snprintf(t, sizeof t, "%u.%02u", v / 100u, v % 100u);
    return t;
}

/* "Kp 8.00  Ki 0.004  Kd 4.00" */
std::string pidTextos(const estado_t& e)
{
    return "Kp " + pidValor(e.kp, PID_ESCALA_KP) + "  Ki " + pidValor(e.ki, PID_ESCALA_KI) +
           "  Kd " + pidValor(e.kd, PID_ESCALA_KD);
}

/* Marca de la opcion activa en las listas de SETTINGS */
#define ACTIVA_T VERDE_T "  <- activa" NORM_T
class Interfaz {
public:
    Interfaz(Enlace& enlace, Mensajes& msg) : enlace_(enlace), msg_(msg) {}

    void manejarTecla(Tecla k);
    void seguirEstado();                /* llamar despues de cada Enlace::tick() */
    void dibujar(uint64_t now);
    bool quiereSalir() const { return salir_; }

private:
    enum class Pantalla { Principal, Settings, Bifurcacion, Interseccion, ColRojo, ColVerde, ColConfirmar,
                          Calibracion, Velocidad, Pid };

    void dibujarCalibracion(const estado_t& e, const char* avisoCfg);
    void dibujarIR(uint8_t ir);
    void dibujarPid(const estado_t& e);

    uint8_t accRestanteVerde(int i) const;                 /* las 2 acciones que no tiene el rojo */
    uint8_t accAzul() const { return static_cast<uint8_t>(6u - accRojo_ - accVerde_); }  /* 1+2+3 = 6 */
    int     nOpciones() const;
    void    irA(Pantalla p, int s)
    {
        pantalla_ = p;
        sel_ = s;
    }

    void p(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
    void opcion(int i, const char* texto, const char* extra = nullptr);

    Enlace&   enlace_;
    Mensajes& msg_;

    Pantalla pantalla_ = Pantalla::Principal;
    int      sel_ = 0;
    uint8_t  accRojo_ = ACC_FRENAR;
    uint8_t  accVerde_ = ACC_RETROCEDER;
    uint8_t  estadoAnt_ = 0xFF;         /* para detectar entrada/salida de EST_CALIBRACION */
    bool     salir_ = false;
    std::string buf_;
};

uint8_t Interfaz::accRestanteVerde(int i) const
{
    int k = 0;
    for (unsigned a = ACC_FRENAR; a <= ACC_VELOCIDAD; a++) {
        if (a != accRojo_) {
            if (k == i) return static_cast<uint8_t>(a);
            k++;
        }
    }
    return ACC_NINGUNA;
}

int Interfaz::nOpciones() const
{
    switch (pantalla_) {
    case Pantalla::Principal:    return 3;
    case Pantalla::Settings:     return 6;
    case Pantalla::Bifurcacion:  return 3;
    case Pantalla::Interseccion: return 2;
    case Pantalla::ColRojo:      return 3;
    case Pantalla::ColVerde:     return 2;
    case Pantalla::ColConfirmar: return 2;
    case Pantalla::Calibracion:  return 2;   /* calibrando: Medir/Reiniciar; si no: Iniciar/Volver */
    case Pantalla::Velocidad:    return static_cast<int>(VEL_NIVELES);
    case Pantalla::Pid:          return static_cast<int>(N_OPC_PID);
    }
    return 1;
}

/* Sigue los cambios de estado del STM32 para la pantalla de calibracion:
 *  - si el STM32 entra a EST_CALIBRACION (por la Pi, por el Monitor Serie o porque
 *    encendio sin calibracion guardada), se muestra la pantalla de calibracion con
 *    "Tomar medicion" seleccionado;
 *  - al terminar, la seleccion pasa a "Volver", para que un Enter de mas no
 *    reinicie la calibracion recien hecha. */
void Interfaz::seguirEstado()
{
    if (!enlace_.sincronizado()) return;
    const uint8_t est = enlace_.estado().estado;
    if (est == estadoAnt_) return;
    const bool calAhora = est == EST_CALIBRACION;
    const bool calAntes = estadoAnt_ == EST_CALIBRACION;
    estadoAnt_ = est;

    if (calAhora && !calAntes) {
        irA(Pantalla::Calibracion, 0);
        msg_.pedirRedibujo();
    } else if (!calAhora && calAntes && pantalla_ == Pantalla::Calibracion) {
        sel_ = 1;
        msg_.pedirRedibujo();
    }
}

void Interfaz::manejarTecla(Tecla k)
{
    const int n = nOpciones();
    switch (k) {
    case Tecla::Arriba: sel_ = (sel_ + n - 1) % n; return;
    case Tecla::Abajo:  sel_ = (sel_ + 1) % n;     return;
    case Tecla::Salir:  salir_ = true;             return;

    case Tecla::Medir:
        if (pantalla_ == Pantalla::Calibracion) enlace_.pedirCalibracion(CMD_CAL_MEDIR);
        return;

    case Tecla::Mas:   enlace_.cambiarVelocidad(+1); return;
    case Tecla::Menos: enlace_.cambiarVelocidad(-1); return;

    case Tecla::Esc:
        switch (pantalla_) {
        case Pantalla::Settings:     irA(Pantalla::Principal, 1); break;
        case Pantalla::Calibracion:  irA(Pantalla::Settings, 2); break;
        case Pantalla::Velocidad:    irA(Pantalla::Settings, 3); break;
        case Pantalla::Pid:          irA(Pantalla::Settings, 4); break;
        case Pantalla::Bifurcacion:  irA(Pantalla::Settings, 0); break;
        case Pantalla::Interseccion: irA(Pantalla::Settings, 5); break;
        case Pantalla::ColRojo:      irA(Pantalla::Settings, 1); break;
        case Pantalla::ColVerde:     irA(Pantalla::ColRojo, accRojo_ - 1); break;
        case Pantalla::ColConfirmar: irA(Pantalla::ColVerde, 0); break;
        default: break;
        }
        return;

    case Tecla::Enter:
        switch (pantalla_) {
        case Pantalla::Principal:
            if (sel_ == 0)      enlace_.pedirStart();
            else if (sel_ == 1) {
                if (enlace_.enMarcha()) msg_.poner(true, "%s", MSG_ERR_MOVIMIENTO);
                else                    irA(Pantalla::Settings, 0);
            }
            else                enlace_.pedirStop();
            break;
        case Pantalla::Settings:
            if (sel_ == 0)      irA(Pantalla::Bifurcacion, 0);
            else if (sel_ == 1) irA(Pantalla::ColRojo, 0);
            else if (sel_ == 2) irA(Pantalla::Calibracion, 0);
            else if (sel_ == 4) irA(Pantalla::Pid, 0);
            else if (sel_ == 5)
                irA(Pantalla::Interseccion, interDeEstado(enlace_.estado()) == CMD_INTER_DERECHA ? 1 : 0);
            else {
                const uint8_t n = enlace_.estado().vel_nivel;
                irA(Pantalla::Velocidad, vel_nivel_valido(n) ? n - 1 : VEL_NIVEL_DEFECTO - 1);
            }
            break;
        case Pantalla::Velocidad:
            enlace_.pedirVelocidad(static_cast<uint8_t>(sel_ + 1));
            break;
        case Pantalla::Pid: {
            uint8_t c = OPC_PID[sel_].cmd;
            if (c == CMD_PID_ACTIVAR && (enlace_.estado().banderas & BAN_PID_ACTIVO))
                c = CMD_PID_DESACTIVAR;
            enlace_.pedirPid(c);
            break;
        }
        case Pantalla::Calibracion:
            if (enlace_.estado().estado == EST_CALIBRACION) {
                enlace_.pedirCalibracion(sel_ == 0 ? CMD_CAL_MEDIR : CMD_CAL_REINICIAR);
            } else if (sel_ == 0) {
                enlace_.pedirCalibracion(CMD_CAL_REINICIAR);   /* empieza desde NEGRO */
            } else {
                irA(Pantalla::Settings, 2);
            }
            break;
        case Pantalla::Bifurcacion:
            enlace_.pedirConfig(static_cast<uint8_t>(CMD_BIF_PRIMERO + sel_));
            break;
        case Pantalla::Interseccion:
            enlace_.pedirConfig(static_cast<uint8_t>(CMD_INTER_PRIMERO + sel_));
            break;
        case Pantalla::ColRojo:
            accRojo_ = static_cast<uint8_t>(ACC_FRENAR + sel_);
            irA(Pantalla::ColVerde, 0);
            break;
        case Pantalla::ColVerde:
            accVerde_ = accRestanteVerde(sel_);
            irA(Pantalla::ColConfirmar, 0);
            break;
        case Pantalla::ColConfirmar:
            if (sel_ == 0) {
                uint8_t c = color_cmd_desde_acciones(accRojo_, accVerde_, accAzul());
                if (c) enlace_.pedirConfig(c);
                irA(Pantalla::Settings, 1);
            } else {
                irA(Pantalla::Settings, 1);
                msg_.poner(false, "Configuracion de colores cancelada.");
            }
            break;
        }
        return;

    default:
        return;
    }
}

void Interfaz::p(const char* fmt, ...)
{
    char tmp[512];
    va_list ap;
    va_start(ap, fmt);
    int r = std::vsnprintf(tmp, sizeof tmp, fmt, ap);
    va_end(ap);
    if (r > 0) buf_.append(tmp, std::min(static_cast<std::size_t>(r), sizeof tmp - 1));
}

void Interfaz::opcion(int i, const char* texto, const char* extra)
{
    p("  %s %s%s" NORM_T "%s" FIN, sel_ == i ? ">" : " ", sel_ == i ? NEGR_T : "", texto,
      extra ? extra : "");
}

void Interfaz::dibujar(uint64_t now)
{
    buf_.clear();
    p("\033[H");
    p(NEGR_T "=== CARRO SEGUIDOR DE LINEA | Raspberry Pi -> STM32 (I2C 0x%02X) ===" NORM_T FIN,
      static_cast<unsigned>(I2C_DIR_STM32));

    const int nv = enlace_.nivel(now);
    const char* txt = nv == 2 ? VERDE_T "OK" : nv == 1 ? AMAR_T "DEGRADADO" : ROJO_T "SIN CONEXION";
    p("Comunicacion : %s" NORM_T "%s" FIN, txt,
      enlace_.versionMala() ? ROJO_T "  VERSION INCOMPATIBLE" NORM_T : "");
    if (nv != 2 && enlace_.ultimaCausa()[0])
        p("Ultimo error : " AMAR_T "%s" NORM_T FIN, enlace_.ultimaCausa());

    const estado_t& e = enlace_.estado();
    if (!enlace_.sincronizado()) {
        p("Esperando la primera trama de estado del STM32..." FIN);
    } else {
        p("Vista STM32  : %s" FIN, (e.banderas & BAN_COM_PERDIDA)
                                       ? ROJO_T "detuvo el carro por perdida de enlace" NORM_T
                                       : "recibe heartbeats");
        if (e.estado == EST_CALIBRACION)         /* aqui ST_COLOR es el color que toca medir */
            p("Estado carro : " NEGR_T "%-18s" NORM_T " Paso %d/%u: medir %s%s" NORM_T "%s%s" FIN,
              estado_nombre(e.estado), calPaso(e.color) + 1, static_cast<unsigned>(CAL_PASOS),
              colorTerm(e.color), color_nombre(e.color),
              (e.banderas & BAN_CAL_MIDIENDO) ? AMAR_T "   [midiendo...]" NORM_T : "",
              (e.banderas & BAN_SENSOR_COLOR_FALLA) ? ROJO_T "   [sensor de color en falla]" NORM_T : "");
        else
            p("Estado carro : " NEGR_T "%-18s" NORM_T " Color bajo sensor: %s%s%s" FIN,
              estado_nombre(e.estado), color_nombre(e.color),
              (e.banderas & BAN_LINEA_PERDIDA) ? "   [linea perdida]" : "",
              (e.banderas & BAN_SENSOR_COLOR_FALLA) ? ROJO_T "   [sensor de color en falla]" NORM_T : "");
        p("Conteo       : Rojo %5u    Verde %5u    Azul %5u" FIN,
          static_cast<unsigned>(e.cuenta_r), static_cast<unsigned>(e.cuenta_g),
          static_cast<unsigned>(e.cuenta_b));
        dibujarIR(e.ir);
        if (vel_nivel_valido(e.vel_nivel))
            p("Velocidad    : nivel %u/%u (%u %% de la base)   [+/-: cambiar]" FIN,
              static_cast<unsigned>(e.vel_nivel), static_cast<unsigned>(VEL_NIVELES),
              static_cast<unsigned>(vel_nivel_pct(e.vel_nivel)));
        else
            p("Velocidad    : " AMAR_T "? (nivel %u invalido)" NORM_T FIN, static_cast<unsigned>(e.vel_nivel));
        if (e.banderas & BAN_PID_ACTIVO)
            p("Seguidor     : " VERDE_T "PID" NORM_T "  %s%s" FIN, pidTextos(e).c_str(),
              (e.banderas & BAN_PID_CENTRANDO) ? AMAR_T "   [curva: centrando]" NORM_T : "");
        else
            p("Seguidor     : correcciones simples (PID desactivado)  %s" FIN, pidTextos(e).c_str());
        if (e.cfg_color)
            p("Colores      : [0x%02X] Rojo=%s, Verde=%s, Azul=%s" FIN, e.cfg_color,
              accion_nombre(color_accion(e.cfg_color, COLOR_ROJO)),
              accion_nombre(color_accion(e.cfg_color, COLOR_VERDE)),
              accion_nombre(color_accion(e.cfg_color, COLOR_AZUL)));
        else
            p("Colores      : (sin configurar)" FIN);
        if (e.cfg_bif) p("Bifurcacion  : [0x%02X] %s" FIN, e.cfg_bif, bif_nombre(e.cfg_bif));
        else           p("Bifurcacion  : (sin configurar)" FIN);
        p("Interseccion : [0x%02X] %s" FIN, interDeEstado(e), inter_nombre(interDeEstado(e)));
        p("Config Pi    : %s%s" NORM_T FIN, enlace_.rutaConfig().c_str(),
          enlace_.restauracionPausada() ? ROJO_T "   [no se pudo aplicar al STM32]"
          : enlace_.aplicandoConfig()   ? AMAR_T "   [aplicando al STM32...]"
                                        : VERDE_T "   [aplicada]");
    }
    p("----------------------------------------------------------------------" FIN);

    const bool mov = estado_en_movimiento(e.estado);
    const char* avisoCfg = mov ? ROJO_T "  (carro en movimiento: no se puede aplicar)" NORM_T : "";

    switch (pantalla_) {
    case Pantalla::Principal:
        p(NEGR_T "MENU PRINCIPAL" NORM_T FIN);
        opcion(0, "START", enlace_.startBloqueado() ? AMAR_T "   (bloqueado hasta elegir STOP)" NORM_T : nullptr);
        opcion(1, "SETTINGS");
        opcion(2, "STOP");
        break;
    case Pantalla::Settings:
        p(NEGR_T "SETTINGS" NORM_T "%s" FIN, avisoCfg);
        opcion(0, "Configurar bifurcaciones");
        opcion(1, "Configurar colores");
        opcion(2, "Calibrar sensor de color",
               e.estado == EST_CALIBRACION ? AMAR_T "   (en curso)" NORM_T : nullptr);
        opcion(3, "Ajustar velocidad");
        opcion(4, "Ajustar PID", (e.banderas & BAN_PID_ACTIVO) ? nullptr : AMAR_T "   (PID desactivado)" NORM_T);
        opcion(5, "Lado de giro en intersecciones");
        break;
    case Pantalla::Velocidad:
        p(NEGR_T "SETTINGS > Ajustar velocidad" NORM_T "   (solo con el carro detenido)" FIN);
        for (int i = 0; i < static_cast<int>(VEL_NIVELES); i++) {
            const uint8_t n = static_cast<uint8_t>(i + 1);
            char t[64];
            std::snprintf(t, sizeof t, "Nivel %u  %3u %% de la base%s   [0x%02X]",
                          static_cast<unsigned>(n), static_cast<unsigned>(vel_nivel_pct(n)),
                          n == VEL_NIVEL_DEFECTO ? " (normal)" : "         ",
                          static_cast<unsigned>(vel_cmd(n)));
            opcion(i, t, e.vel_nivel == n ? ACTIVA_T : nullptr);
        }
        break;
    case Pantalla::Calibracion:
        dibujarCalibracion(e, avisoCfg);
        break;
    case Pantalla::Pid:
        dibujarPid(e);
        break;
    case Pantalla::Bifurcacion:
        p(NEGR_T "SETTINGS > Configurar bifurcaciones" NORM_T "%s" FIN, avisoCfg);
        for (int i = 0; i < 3; i++) {
            uint8_t c = static_cast<uint8_t>(CMD_BIF_PRIMERO + i);
            char t[96];
            std::snprintf(t, sizeof t, "%-46s [0x%02X]", bif_nombre(c), c);
            opcion(i, t, e.cfg_bif == c ? ACTIVA_T : nullptr);
        }
        break;
    case Pantalla::Interseccion:
        p(NEGR_T "SETTINGS > Lado de giro en intersecciones" NORM_T "%s" FIN, avisoCfg);
        for (int i = 0; i < 2; i++) {
            uint8_t c = static_cast<uint8_t>(CMD_INTER_PRIMERO + i);
            char t[96];
            std::snprintf(t, sizeof t, "%-46s [0x%02X]", inter_nombre(c), c);
            opcion(i, t, interDeEstado(e) == c ? ACTIVA_T : nullptr);
        }
        break;
    case Pantalla::ColRojo:
        p(NEGR_T "SETTINGS > Configurar colores (paso 1/3): accion para el ROJO" NORM_T "%s" FIN, avisoCfg);
        for (int i = 0; i < 3; i++) opcion(i, accion_nombre(static_cast<uint8_t>(ACC_FRENAR + i)));
        break;
    case Pantalla::ColVerde:
        p(NEGR_T "SETTINGS > Configurar colores (paso 2/3): accion para el VERDE" NORM_T "%s" FIN, avisoCfg);
        p("    Rojo = %s" FIN, accion_nombre(accRojo_));
        for (int i = 0; i < 2; i++) opcion(i, accion_nombre(accRestanteVerde(i)));
        break;
    case Pantalla::ColConfirmar: {
        uint8_t c = color_cmd_desde_acciones(accRojo_, accVerde_, accAzul());
        p(NEGR_T "SETTINGS > Configurar colores (paso 3/3): confirmar" NORM_T "%s" FIN, avisoCfg);
        p("    Rojo = %s, Verde = %s, Azul = %s" FIN, accion_nombre(accRojo_),
          accion_nombre(accVerde_), accion_nombre(accAzul()));
        p("    Trama: %s (0x%02X)" FIN, cmd_nombre(c), c);
        opcion(0, "Enviar configuracion");
        opcion(1, "Cancelar");
        break;
    }
    }

    p("----------------------------------------------------------------------" FIN);
    p("%s%s" NORM_T FIN, msg_.esError() ? ROJO_T : VERDE_T, msg_.texto().c_str());
    p("Flechas: mover   Enter: elegir   Esc: volver   +/-: velocidad   q: salir (envia STOP)%s" FIN,
      pantalla_ == Pantalla::Calibracion ? "   m: medir" : "");
    p("\033[J");
    escribirStdout(buf_);
}

/* Sensores infrarrojos (ST_IR, protocolo v0x04), de S1 (izquierda) a S5 (derecha):
 *   [#] en verde = ese sensor ve la linea, [ ] = no la ve.  Al final, el texto 0/1. */
void Interfaz::dibujarIR(uint8_t ir)
{
    char txt[IR_N + 1];
    p("Sensores IR  :");
    for (uint8_t n = 1; n <= IR_N; n++)
        p("  S%u %s" NORM_T, static_cast<unsigned>(n),
          ir_ve_linea(ir, n) ? VERDE_T NEGR_T "[#]" : "[ ]");
    p("   (%s)" FIN, ir_texto(ir, txt));
}

void Interfaz::dibujarPid(const estado_t& e)
{
    const bool activo = (e.banderas & BAN_PID_ACTIVO) != 0;
    p(NEGR_T "SETTINGS > Ajustar PID" NORM_T "   (solo con el carro detenido)" FIN);
    p("    PID: %s" NORM_T "    Kp = " NEGR_T "%s" NORM_T "   Ki = " NEGR_T "%s" NORM_T
      "   Kd = " NEGR_T "%s" NORM_T FIN,
      activo ? VERDE_T "ACTIVO" : AMAR_T "DESACTIVADO",
      pidValor(e.kp, PID_ESCALA_KP).c_str(), pidValor(e.ki, PID_ESCALA_KI).c_str(),
      pidValor(e.kd, PID_ESCALA_KD).c_str());
    p("    Pasos: Kp %s   Ki %s   Kd %s" FIN,
      pidValor(PID_PASO_KP, PID_ESCALA_KP).c_str(), pidValor(PID_PASO_KI, PID_ESCALA_KI).c_str(),
      pidValor(PID_PASO_KD, PID_ESCALA_KD).c_str());
    p(FIN);
    for (std::size_t i = 0; i < N_OPC_PID; i++) {
        const char* texto = OPC_PID[i].texto;
        if (OPC_PID[i].cmd == CMD_PID_ACTIVAR) texto = activo ? "Desactivar el PID" : "Activar el PID";
        opcion(static_cast<int>(i), texto);
    }
    p(FIN);
    p("    Como ajustar: Ki y Kd en 0, subir Kp hasta que siga bien las curvas (si zigzaguea," FIN);
    p("    bajarlo un poco); despues subir Kd hasta que deje de zigzaguear (si tiembla, bajarlo);" FIN);
    p("    Ki al final y chico, solo si en las rectas queda corrido. Cada cambio queda guardado." FIN);
}

void Interfaz::dibujarCalibracion(const estado_t& e, const char* avisoCfg)
{
    p(NEGR_T "SETTINGS > Calibrar sensor de color" NORM_T "%s" FIN, avisoCfg);
    const bool calibrando = e.estado == EST_CALIBRACION;
    const int  paso = calibrando ? calPaso(e.color) : -1;

    /* Avance:  [ok] NEGRO  [ok] BLANCO  [>>] AZUL  [  ] ROJO  [  ] VERDE */
    std::string fila = "    ";
    for (unsigned k = 0; k < CAL_PASOS; k++) {
        const uint8_t c = cal_color_paso(static_cast<uint8_t>(k));
        const int ik = static_cast<int>(k);
        const char* marca = !calibrando ? ""
                          : ik < paso   ? VERDE_T "[ok] " NORM_T
                          : ik == paso  ? AMAR_T "[>>] " NORM_T
                                        : "[  ] ";
        fila += marca;
        fila += colorTerm(c);
        fila += color_nombre(c);
        fila += NORM_T;
        if (k + 1 < CAL_PASOS) fila += calibrando ? "   " : " -> ";
    }
    p("%s" FIN, fila.c_str());

    if (calibrando) {
        p(FIN);
        p("    Paso %d/%u: coloque el sensor sobre " NEGR_T "%s%s" NORM_T
          ", quieto y a la misma altura que en la pista." FIN,
          paso + 1, static_cast<unsigned>(CAL_PASOS), colorTerm(e.color), color_nombre(e.color));
        if (e.banderas & BAN_CAL_MIDIENDO)
            p(AMAR_T "    MIDIENDO... no mueva el sensor." NORM_T FIN);
        else
            p("    Despues elija \"Tomar medicion\" (o presione m)." FIN);
        p(FIN);
        opcion(0, "Tomar medicion");
        opcion(1, "Reiniciar desde NEGRO");
        p(FIN);
        p("    START queda bloqueado hasta terminar los %u pasos. Para salir sin terminar," FIN,
          static_cast<unsigned>(CAL_PASOS));
        p("    reinicie el STM32: vuelve a cargar la calibracion guardada (si habia una)." FIN);
    } else {
        p(FIN);
        p("    Se mide una referencia de cada color, en ese orden. NEGRO y BLANCO son las" FIN);
        p("    referencias de \"sin color\"; AZUL, ROJO y VERDE, los segmentos de la pista." FIN);
        p("    Use los mismos materiales y la misma luz que en la pista." FIN);
        p("    El STM32 guarda la calibracion en su flash: sirve para los siguientes encendidos." FIN);
        p(FIN);
        opcion(0, "Iniciar calibracion");
        opcion(1, "Volver");
    }
}

/* ============================================================================
 * 7. APLICACION (bucle principal)
 * ==========================================================================*/
class Aplicacion {
public:
    bool abrirBus(const std::string& dev) { return bus_.abrir(dev); }
    void rutaConfig(const std::string& r) { rutaCfg_ = r; }

    int ejecutar()
    {
        terminal_.modoCrudo();
        escribirStdout("\033[2J\033[?25l");             /* limpiar pantalla, ocultar cursor */

        ConfigCarro fabrica;                            /* solo si no hay archivo y el STM32 */
        fabrica.color = CMD_COL_FRE_RET_VEL;            /* tampoco tiene configuracion       */
        fabrica.bif   = CMD_BIF_SENSADO;
        fabrica.vel   = VEL_NIVEL_DEFECTO;
        if (enlace_.usarConfig(rutaCfg_, fabrica))
            msgs_.poner(false, "Configuracion cargada de %s. Conectando con el STM32...", rutaCfg_.c_str());
        else
            msgs_.poner(false, "Sin %s: se creara con la configuracion del STM32. Conectando...",
                        rutaCfg_.c_str());

        uint64_t proxTick = reloj::ahoraMs(), proxDibujo = 0;
        while (!g_senal && !interfaz_.quiereSalir()) {
            uint64_t now = reloj::ahoraMs();
            int espera = proxTick > now ? static_cast<int>(proxTick - now) : 0;
            if (teclado_.hayPendientes() && espera > static_cast<int>(T_ESC_MS))
                espera = static_cast<int>(T_ESC_MS);

            pollfd pf{ teclado_.cerrado() ? -1 : STDIN_FILENO, POLLIN, 0 };
            if (::poll(&pf, 1, espera) > 0 && (pf.revents & (POLLIN | POLLHUP))) teclado_.leer();

            now = reloj::ahoraMs();
            Tecla k;
            while ((k = teclado_.siguiente(now)) != Tecla::Nada) {
                interfaz_.manejarTecla(k);
                msgs_.pedirRedibujo();
            }
            if (now >= proxTick) {
                enlace_.tick(now);
                interfaz_.seguirEstado();
                proxTick += PERIODO_TICK_MS;
                if (proxTick <= now) proxTick = now + PERIODO_TICK_MS;
            }
            if (msgs_.tomarRedibujo() || now >= proxDibujo) {
                interfaz_.dibujar(now);
                proxDibujo = now + PERIODO_DIBUJO_MS;
            }
        }

        enlace_.enviarStopAlSalir();
        terminal_.restaurar();
        std::cout << "Programa terminado: se envio STOP al STM32." << std::endl;
        return 0;
    }

private:
    std::string rutaCfg_ = "carro_config.txt";
    /* El orden importa: el bus se destruye (cierra) al final */
    BusI2C   bus_;
    Mensajes msgs_;
    Enlace   enlace_{ bus_, msgs_ };
    Terminal terminal_;
    Teclado  teclado_;
    Interfaz interfaz_{ enlace_, msgs_ };
};

}  // namespace

/* ============================================================================
 * 8. main
 * ==========================================================================*/
/* carro_config.txt en la misma carpeta que el ejecutable (asi no depende de desde
 * donde se lance el programa) */
static std::string rutaConfigPorDefecto()
{
    char exe[PATH_MAX];
    const ssize_t n = ::readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (n <= 0) return "carro_config.txt";
    exe[n] = '\0';
    std::string dir(exe);
    const std::size_t barra = dir.rfind('/');
    return (barra == std::string::npos) ? "carro_config.txt"
                                        : dir.substr(0, barra + 1) + "carro_config.txt";
}

int main(int argc, char** argv)
{
    std::string dev = "/dev/i2c-1";
    std::string cfg = rutaConfigPorDefecto();

    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "--bus" && i + 1 < argc) {
            dev = argv[++i];
        } else if (arg == "--config" && i + 1 < argc) {
            cfg = argv[++i];
        } else {
            std::cerr << "Uso: " << argv[0] << " [--bus /dev/i2c-N] [--config archivo]\n";
            return 2;
        }
    }

    struct sigaction sa{};
    sa.sa_handler = manejadorSenal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    sigaction(SIGHUP, &sa, nullptr);

    Aplicacion app;
    app.rutaConfig(cfg);
    if (!app.abrirBus(dev)) {
        const int e = errno;
        std::cerr << "No se pudo abrir " << dev << ": " << BusI2C::explicarErrno(e) << "\n";
        return 1;
    }
    return app.ejecutar();
}
