#include <WiFi.h>
#include <WiFiUdp.h>

// ===========================
// 1. CONFIGURACIÓN DE RED WiFi
// ===========================
// Nombre de la red WiFi a la que nos queremos conectar:
const char* ssid = "Tatsuki";         // ← Cambia esto por tu SSID real
// Contraseña de la red WiFi:
const char* password = "Sasamuri8";   // ← Cambia esto por tu contraseña real

// ===========================
// 2. CONFIGURACIÓN DE UDP
// ===========================
// Creamos un objeto WiFiUDP para manejar la comunicación UDP:
WiFiUDP Udp;
// Puerto local en el que escucharemos los mensajes UDP entrantes:
const unsigned int localUdpPort = 12345;
// Buffer de caracteres donde almacenamos temporalmente el paquete entrante:
char incomingPacket[255];
// Variable de tipo String para facilitar la manipulación de datos recibidos:
String data = "";

// ===========================
// 3. PINES PARA EL CONTROL DE MOTORES
// ===========================
// Pines digitales conectados a IN1, IN2, IN3, IN4 de los drivers de los 2 motores:
// (ajusta según el driver que estés usando, por ejemplo L298N, TB6612, etc.)
const int IN1 = 18;
const int IN2 = 19;
const int IN3 = 33;
const int IN4 = 32;
// Pines PWM/ENA y ENB (canales de velocidad) para habilitar y variar la velocidad:
const int ENA = 5;   // PWM del motor izquierdo
const int ENB = 25;  // PWM del motor derecho

// ===========================
// 4. CONSTANTES PARA CONTROL DE VELOCIDAD
// ===========================
// Valor máximo que acepta la función analógica (PWM) en Arduino/ESP32:
const int PWM_MAX = 255;      
// Velocidad máxima esperada en el protocolo UDP (en el ejemplo, de 0 a 100)
const float maxSpeed = 100.0; 

// ===========================
// 5. SETUP: SE EJECUTA UNA VEZ AL INICIAR
// ===========================
void setup() {
  // 5.1 Inicialización del puerto serie para debug:
  Serial.begin(115200);

  // 5.2 Configura cada pin de control de los motores como salida:
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  // 5.3 Configura un LED integrado opcional (pin 2 en muchas placas ESP32)
  //     para indicar el estado de conexión WiFi/UDP:
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW); // Inicialmente apagado

  // 5.4 INICIAR CONEXIÓN A LA RED WiFi
  WiFi.begin(ssid, password);
  Serial.print("Conectando a WiFi");
  // Esperamos hasta que el módulo se conecte a la red WiFi
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print("."); // imprime puntos mientras intenta conectar
  }
  // Una vez conectado:
  Serial.println("\n✅ Conectado a WiFi");
  Serial.print("IP local asignada: ");
  Serial.println(WiFi.localIP()); // Muestra en pantalla la dirección IP obtenida

  // 5.5 INICIAR SERVICIO UDP
  Udp.begin(localUdpPort);
  Serial.print("Esperando mensajes en el puerto UDP: ");
  Serial.println(localUdpPort);

  // Encender LED para indicar que todo está listo
  digitalWrite(2, HIGH);
}

// ===========================
// 6. LOOP: SE EJECUTA CONTINUAMENTE
// ===========================
void loop() {
  // 6.1 Mensaje de paso por el loop (solo para debug en Serial)
  Serial.println("Entre al loop");

  // 6.2 Verificamos si llegó algún paquete UDP
  int packetSize = Udp.parsePacket();
  if (packetSize) { // Si packetSize > 0, significa que hay datos entrantes
    Serial.println("Hay datos entrantes");

    // 6.3 Leemos el paquete UDP recibido en el buffer incomingPacket:
    int len = Udp.read(incomingPacket, 255);
    // Si la longitud es mayor a 0, agregamos terminador de cadena:
    if (len > 0) {
      incomingPacket[len] = 0; // Asegura que el string termine con '\0'
    }

    // 6.4 Mostramos en el monitor serie el contenido del paquete:
    Serial.print("Mensaje UDP recibido: ");
    Serial.println(incomingPacket);

    // 6.5 PROCESAMIENTO BÁSICO: Se espera que incomingPacket tenga formato "v1,v2"
    //     donde v1 y v2 son valores de velocidad para cada motor.
    int sepIndex = String(incomingPacket).indexOf(',');
    if (sepIndex > 0) {
      // 6.5.1 Convertimos la parte antes de la coma a flotante:
      float vel1 = String(incomingPacket).substring(0, sepIndex).toFloat();
      // 6.5.2 Convertimos la parte después de la coma a flotante:
      float vel2 = String(incomingPacket).substring(sepIndex + 1).toFloat();

      // 6.6 LLAMAMOS A moverMotor para cada lado:
      //       - Motor izquierdo: velocidad vel1, pines IN1, IN2 y PWM en ENA
      moverMotor(vel1, IN1, IN2, ENA);
      //       - Motor derecho: velocidad -vel2 (negamos para invertir sentido),
      //         pines IN3, IN4 y PWM en ENB
      moverMotor(-vel2, IN3, IN4, ENB);
    }
  }

  // 6.7 Si no hay paquete, el código vuelve a reevaluar parsePacket() en el siguiente loop
  //       (podrías agregar debounce, timeouts, etc. si lo requieres).
}

// ===========================
// 7. FUNCIÓN moverMotor
// ===========================
// Esta función recibe:
//   - vel: velocidad deseada (float), positiva hacia adelante, negativa hacia atrás.
//   - in1, in2: pines digitales para controlar dirección de giro.
//   - pwmPin: pin encargado de la señal PWM (ENA o ENB) para modular la velocidad.
//  
// Su lógica principal es:
//   1) Calcular el valor PWM proporcional a la magnitud de vel
//   2) Fijar HIGH/LOW en in1 e in2 para determinar sentido de giro
//   3) Escribir el PWM en pwmPin
void moverMotor(float vel, int in1, int in2, int pwmPin) {
  // 7.1 CALCULAR VALOR PWM:
  //     - abs(vel) obtiene valor absoluto de la velocidad (0 a maxSpeed).
  //     - (abs(vel) / maxSpeed) escala al rango [0.0, 1.0].
  //     - multiplicamos por PWM_MAX (255) y convertimos a int.
  //     - min(..., PWM_MAX) evita que supere el límite.
  int pwm = min((int)(abs(vel) / maxSpeed * PWM_MAX), PWM_MAX);

  // 7.2 DETERMINAR SENTIDO DE GIRO:
  if (vel > 0) {
    // Velocidad positiva → Girar “hacia adelante”
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } 
  else if (vel < 0) {
    // Velocidad negativa → Girar “hacia atrás”
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } 
  else {
    // vel == 0 → Detener el motor (ambos pines en LOW)
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  // 7.3 ENVIAR SEÑAL PWM AL PIN CORRESPONDIENTE:
  //     En Arduino estándar se usa analogWrite(pin, pwm). 
  //     En ESP32 moderno, se recomienda usar ledcWrite(canal, pwm) 
  //     tras configurar previamente un canal LEDC en setup().
  //     Pero aquí se usa analogWrite por compatibilidad de ejemplos:
  analogWrite(pwmPin, pwm);
}
