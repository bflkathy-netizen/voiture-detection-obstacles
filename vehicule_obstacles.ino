#include <Servo.h> // Inclusion de la bibliothèque pour contrôler un servomoteur

// ===== DÉFINITION DES BROCHES =====
#define ENA 5 // Broche PWM de vitesse du moteur A (gauche)
#define ENB 6 // Broche PWM de vitesse du moteur B (droite)
#define IN1 7 // Broche de direction moteur A (sens 1)
#define IN2 8 // Broche de direction moteur A (sens 2)
#define IN3 9 // Broche de direction moteur B (sens 1)
#define IN4 11 // Broche de direction moteur B (sens 2)
#define LED 13 // Broche de la LED intégrée à l'Arduino
#define SERVO_PIN 3 // Broche de signal du servomoteur
#define ECHO_PIN A4 // Broche ECHO du capteur ultrason (réception)
#define TRIG_PIN A5 // Broche TRIG du capteur ultrason (émission)

Servo myservo; // Création de l'objet servomoteur

// ===== VARIABLES GLOBALES =====
unsigned int servoPos = 90; // Position initiale du servo (centre = 90°)
int servoDirection = 1; // Sens de balayage : 1 = droite, -1 = gauche
unsigned long lastServoMoveTime = 0; // Horodatage du dernier mouvement du servo (ms)
const int SERVO_SWEEP_DELAY = 5; // Délai entre chaque pas de balayage (ms)
const int SERVO_STEP_SIZE = 3; // Angle parcouru à chaque pas (degrés)
const int MIN_SERVO_ANGLE = 60; // Angle minimal du balayage (degrés)
const int MAX_SERVO_ANGLE = 120; // Angle maximal du balayage (degrés)

unsigned char carSpeed = 250; // Vitesse des moteurs (0-255, PWM)
bool state = LOW; // État de la LED (allumée ou éteinte)
char currentCmd = 's'; // Commande en cours ('s' = stop par défaut)

#define STOP_DISTANCE 25 // Distance minimale en cm avant d'arrêter le robot
unsigned long lastCommandTime = 0; // Horodatage de la dernière commande reçue (ms)
const int TIMEOUT = 200; // Délai max sans commande avant arrêt auto (ms)

int distanceFront = 0; // Distance mesurée par le capteur ultrason (cm)

// Variables internes pour la mesure de distance non-bloquante
unsigned long lastTrigTime = 0; // Horodatage du dernier déclenchement ultrason
unsigned long duration = 0; // Durée de l'écho ultrason (µs)
int distanceState = 0; // État de la machine à états : 0=idle, 1=trig, 2=écho, 3=fini

// ===== FONCTIONS DE CONTRÔLE DES MOTEURS =====
void forward() {
  analogWrite(ENA, carSpeed); // Active le moteur A à la vitesse définie
  analogWrite(ENB, carSpeed); // Active le moteur B à la vitesse définie
  digitalWrite(IN1, HIGH); // Moteur A : sens avant (IN1=HIGH, IN2=LOW)
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); // Moteur B : sens avant (IN3=LOW, IN4=HIGH)
  digitalWrite(IN4, HIGH);
}

void back() {
  analogWrite(ENA, carSpeed); // Active le moteur A à la vitesse définie
  analogWrite(ENB, carSpeed); // Active le moteur B à la vitesse définie
  digitalWrite(IN1, LOW); // Moteur A : sens arrière (IN1=LOW, IN2=HIGH)
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); // Moteur B : sens arrière (IN3=HIGH, IN4=LOW)
  digitalWrite(IN4, LOW);
}

void left() {
  analogWrite(ENA, carSpeed); // Active les deux moteurs
  analogWrite(ENB, carSpeed);
  digitalWrite(IN1, LOW); // Moteur A tourne en arrière
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); // Moteur B tourne en avant → rotation à gauche
  digitalWrite(IN4, HIGH);
}

void right() {
  analogWrite(ENA, carSpeed); // Active les deux moteurs
  analogWrite(ENB, carSpeed);
  digitalWrite(IN1, HIGH); // Moteur A tourne en avant
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); // Moteur B tourne en arrière → rotation à droite
  digitalWrite(IN4, LOW);
}

void stopCar() {
  analogWrite(ENA, 0); // Coupe l'alimentation du moteur A (vitesse = 0)
  analogWrite(ENB, 0); // Coupe l'alimentation du moteur B (vitesse = 0)
  digitalWrite(IN1, LOW); // Met toutes les broches de direction à LOW
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}

// ===== FONCTION DE BALAYAGE DU SERVOMOTEUR =====
void sweepServo() {
  if (millis() - lastServoMoveTime > SERVO_SWEEP_DELAY) { // Vérifie si le délai est écoulé
    lastServoMoveTime = millis(); // Met à jour l'horodatage
    servoPos += servoDirection * SERVO_STEP_SIZE; // Calcule la nouvelle position

    // Inverse le sens de balayage si l'angle maximal est atteint
    if (servoDirection == 1 && servoPos >= MAX_SERVO_ANGLE) {
      servoDirection = -1;
    }
    // Inverse le sens de balayage si l'angle minimal est atteint
    else if (servoDirection == -1 && servoPos <= MIN_SERVO_ANGLE) {
      servoDirection = 1;
    }

    // Sécurité : clamp pour éviter de dépasser les limites physiques
    if (servoPos > MAX_SERVO_ANGLE) servoPos = MAX_SERVO_ANGLE;
    if (servoPos < MIN_SERVO_ANGLE) servoPos = MIN_SERVO_ANGLE;

    myservo.write(servoPos); // Applique la position au servo
  }
}

// ===== FONCTION DE CHANGEMENT D'ÉTAT DE LA LED =====
void stateChange() {
  state = !state; // Inverse l'état de la LED (toggle)
  digitalWrite(LED, state); // Applique le nouvel état à la broche LED
}

// ===== MESURE DE DISTANCE NON-BLOQUANTE (machine à états) =====
void measureDistanceNonBlocking() {
  static unsigned long echoStartTime = 0; // Horodatage du début de l'écho (µs)
  static unsigned long echoEndTime = 0; // Horodatage de la fin de l'écho (µs)

  switch (distanceState) {
    case 0: // État IDLE : envoi de l'impulsion de déclenchement
      digitalWrite(TRIG_PIN, LOW);
      delayMicroseconds(2); // Assure que TRIG est bien à LOW avant de démarrer
      digitalWrite(TRIG_PIN, HIGH);
      delayMicroseconds(10); // Impulsion HIGH de 10µs pour déclencher le capteur
      digitalWrite(TRIG_PIN, LOW);
      lastTrigTime = micros(); // Mémorise l'instant d'envoi
      distanceState = 1; // Passe à l'état d'attente de l'écho montant
      break;

    case 1: // Attente du front montant de l'écho (signal HIGH)
      if (digitalRead(ECHO_PIN) == HIGH) {
        echoStartTime = micros(); // Mémorise le début de l'écho
        distanceState = 2; // Passe à l'état d'attente de la fin de l'écho
      } else if (micros() - lastTrigTime > 25000) { // Timeout : aucun écho reçu après 25ms
        distanceFront = 999; // Valeur par défaut = obstacle non détecté / trop loin
        distanceState = 0; // Retour à l'état idle
      }
      break;

    case 2: // Attente du front descendant de l'écho (signal LOW)
      if (digitalRead(ECHO_PIN) == LOW) {
        echoEndTime = micros(); // Mémorise la fin de l'écho
        duration = echoEndTime - echoStartTime; // Calcule la durée de l'écho en µs
        if (duration == 0) {
          distanceFront = 999; // Durée nulle = mesure invalide
        } else {
          distanceFront = duration / 58; // Conversion en cm : 58µs ≈ 1 cm (aller-retour)
        }
        distanceState = 0; // Retour à l'état idle pour la prochaine mesure
      } else if (micros() - echoStartTime > 25000) { // Timeout : écho trop long (objet collé ?)
        distanceFront = 999; // Mesure invalide
        distanceState = 0; // Retour à l'état idle
      }
      break;
  }
}

// ===== SETUP : initialisation du programme =====
void setup() {
  Serial.begin(9600); // Initialise la communication série à 9600 bauds (Bluetooth)
  myservo.attach(SERVO_PIN); // Connecte le servomoteur à sa broche
  myservo.write(90); // Place le servo en position centrale (90°)

  pinMode(LED, OUTPUT); // Configure la LED comme sortie
  pinMode(ECHO_PIN, INPUT); // Configure la broche ECHO comme entrée
  pinMode(TRIG_PIN, OUTPUT); // Configure la broche TRIG comme sortie

  // Configure toutes les broches du pont en H comme sorties
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);

  stopCar(); // S'assure que le robot est à l'arrêt au démarrage
}

// ===== LOOP : boucle principale =====
void loop() {
  // ---- Gestion du servomoteur ----
  if (currentCmd == 's') {
    myservo.write(90); // Robot arrêté → servo revient au centre
    servoPos = 90; // Réinitialise la position interne pour un redémarrage propre
  } else {
    sweepServo(); // Robot en mouvement → balayage gauche/droite
  }

  // ---- Lecture de la commande Bluetooth ----
  if (Serial.available() > 0) { // Vérifie si un caractère est disponible sur le port série
    char c = Serial.read(); // Lit le caractère reçu
    if (c != '\n' && c != '\r') { // Ignore les caractères de fin de ligne
      currentCmd = c; // Met à jour la commande courante
      lastCommandTime = millis(); // Remet à zéro le timer de timeout
    }
  }

  // ---- Mesure de distance ultrason (non-bloquante) ----
  measureDistanceNonBlocking(); // Appelle la machine à états à chaque itération

  // ---- Timeout : arrêt automatique si plus de commande reçue ----
  if (millis() - lastCommandTime > TIMEOUT) {
    stopCar(); // Arrête les moteurs
    currentCmd = 's'; // Force l'état stop (recentre aussi le servo)
    return; // Sort de la loop sans exécuter la suite
  }

  // ---- Sécurité obstacle : arrêt si obstacle trop proche en marche avant ----
  if (distanceFront <= STOP_DISTANCE && currentCmd == 'f') {
    stopCar(); // Arrête les moteurs immédiatement
    currentCmd = 's'; // Force l'état stop
    return; // Sort de la loop
  }

  // ---- Exécution de la commande reçue ----
  switch (currentCmd) {
    case 'f': forward(); break; // 'f' → avancer
    case 'b': back(); break; // 'b' → reculer
    case 'l': left(); break; // 'l' → tourner à gauche
    case 'r': right(); break; // 'r' → tourner à droite
    case 's': stopCar(); break; // 's' → arrêt
    case 'a': // 'a' → toggle LED
      stateChange();
      currentCmd = 'x'; // Change la commande pour éviter le spam de la LED
      break;
  }
}
