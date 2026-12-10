# Microservizio: `mar-serial-bridge`

**Hardware Abstraction Layer** tra MQTT e gli Arduino (moto + ultrasuoni opzionale), più lettura IMU I2C.

Traduce `mar/control/motion` / `mar/safety/estop` in frame `CMD:*` USB e pubblica telemetria hardware sul bus MQTT.  
Specifica di sistema: [`../ARCHITECTURE.md`](../ARCHITECTURE.md). Firmware: [`../mar-firmware/README.md`](../mar-firmware/README.md).

---

## Ruolo

1. Apre la seriale verso il firmware motion (`mar-firmware`) a **115200** baud.
2. Invia heartbeat `CMD:PING` ogni **0.2 s** (watchdog MCU ~1 s).
3. Traduce comandi MQTT in linee seriali.
4. Pubblica telemetria hardware e, se presente, range ultrasuoni.
5. Legge **MPU-6050** su I2C bus 1 address `0x68` a 100 Hz → `mar/imu/raw`.
6. Autodetect dual-Arduino tramite `port_roles.py`.

---

## Dual Arduino / `port_roles`

`port_roles.py` sonda `/dev/ttyACM*` e `/dev/ttyUSB*`, classifica le porte in base ai banner e riassegna periodicamente (rescans ~10 s).

| Ruolo | Banner tipici |
| :--- | :--- |
| `motion` | `MAR_STEREO_CONTROLLER`, `ARDUINO_READY` |
| `ultrasonic` | `MAR_US_READY` |

`SERIAL_PORT` / `ULTRASONIC_PORT` sono preferenze, ma il ruolo viene verificato.  
Sketch US di riferimento: [`../local/ultrasonic_makeblock_a2/`](../local/ultrasonic_makeblock_a2/).

Output US tipici: `US:{cm}`, `TLM:US={cm}`, `PONG` su `P`. No-echo ≈ **400 cm** (valori ≥390 cm ignorati dal world model).

---

## Mapping MQTT → seriale

| Ingresso MQTT | Uscita seriale tipica |
| :--- | :--- |
| `mar/control/motion` `{cmd:"FORWARD", param:"50"}` | `CMD:FORWARD,50` |
| `cmd:"STOP"` / ESTOP | `CMD:STOP` |
| `STOP_TERRA` | `CMD:STOP_TERRA` |
| `TURN_L` / `TURN_R` | `CMD:TURN_L` / `CMD:TURN_R` |
| Alias italiani | `AVANTI`, `GIRA_SX`, … se presenti nel payload |

`mar/safety/estop` → stop immediato sulla seriale motion.

Heartbeat indipendente: `CMD:PING` @ `1/HEARTBEAT_SEC` (default 5 Hz).

---

## Topic MQTT

| Topic | Dir | Contenuto |
| :--- | :--- | :--- |
| `mar/control/motion` | sub | Comandi da decision-engine / gateway |
| `mar/safety/estop` | sub | Arresto immediato (QoS tipico 2) |
| `mar/imu/raw` | pub | gyro/acc, rate_hz, source `mpu6050` |
| `mar/imu/status` | pub | available / reason |
| `mar/ultrasonic/range` | pub | `us_cm`, `source`, `simulated`, `echo` |
| `mar/hardware/telemetry` | pub | TLM firmware / batt / US echo |
| `mar/hardware/status` | pub | porte, connected flags, port_roles (~1 Hz) |

Forme JSON: [`../ARCHITECTURE.md` §7](../ARCHITECTURE.md).

---

## Variabili d’ambiente

| Env | Default codice | Note |
| :--- | :--- | :--- |
| `MQTT_BROKER` / `MQTT_PORT` | `localhost` / `1883` | |
| `SERIAL_PORT` | `/dev/ttyACM0` | Preferenza motion |
| `SERIAL_BAUD` | `115200` | |
| `HEARTBEAT_SEC` | `0.2` | |
| `IMU_ENABLED` | `true` | |
| `IMU_I2C_BUS` | `1` | |
| `IMU_ADDRESS` | `0x68` | |
| `IMU_RATE_HZ` | `100` | |
| `ULTRASONIC_ENABLED` | `true` | |
| `ULTRASONIC_AUTO_FALLBACK` | `false` | **compose: `true`** |
| `PORT_RESCAN_S` | `10` | |

---

## Struttura

```text
mar-serial-bridge/
├── main.py
├── serial_driver.py
├── imu_driver.py
├── ultrasonic_driver.py
├── port_roles.py
├── requirements.txt
├── Dockerfile
└── README.md
```

---

## Avvio

```bash
pip install -r requirements.txt
MQTT_BROKER=localhost python main.py
```

In Compose/K8s il pod è `privileged` con mount `/dev`.

### Verifica

```bash
mosquitto_sub -t 'mar/hardware/status' -v
mosquitto_sub -t 'mar/imu/raw' -v
# deve comparire motion_connected=true e banner MAR_STEREO_CONTROLLER lato MCU
```
