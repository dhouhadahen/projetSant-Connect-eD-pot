// Projet : Système multi-capteurs avec Arduino
// Description : Ce projet lit plusieurs capteurs (MPU-6050, DHT22, FSR) et contrôle des actionneurs (moteur, LED RGB, buzzer, écran OLED)
// ------------------------------------

// Inclure les bibliothèques nécessaires
#include <Arduino.h>      // Bibliothèque de base d'Arduino
#include "Wire.h"         // Pour communiquer avec le MPU-6050 en I2C
#include "DHT.h"          // Pour le capteur de température/humidité DHT22
#include <math.h>         // Pour les calculs mathématiques (racine carrée, etc.)

// Bibliothèque pour l'écran OLED
#include <U8g2lib.h>
// Configuration de l'écran OLED 128x64 pixels
U8G2_SSD1306_128X64_NONAME_1_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

// ------------------------------------
// 1. DÉFINITIONS DES BROCHES ET PARAMÈTRES
// ------------------------------------

// Capteur DHT22 (température/humidité)
#define DHTTYPE DHT22                     // Type de capteur : DHT22
const int DHTPin = 2;                     // Broche D2 connectée au DHT22
const long DHT_MPU_INTERVAL = 2000;       // Lecture toutes les 2 secondes

// Moteur vibrant et capteur de pression (FSR)
const int VIBRATION_MOTOR_PIN = 4;        // Moteur sur D4
const int FSR_PIN = A0;                   // FSR sur l'entrée analogique A0

// Seuils pour le FSR (valeur analogique de 0 à 1023)
const int PRESSURE_LOW_THRESHOLD = 400;   // Seuil bas
const int PRESSURE_MED_THRESHOLD = 600;   // Seuil moyen
const int PRESSURE_HIGH_THRESHOLD = 850;  // Seuil haut

// Seuils pour le potentiomètre (valeur mappée de 0 à 5000)
const int POT_LOW_THRESHOLD = 1000;       // Niveau 1 : LED jaune
const int POT_MED_THRESHOLD = 2500;       // Niveau 2 : LED orange + vibration
const int POT_HIGH_THRESHOLD = 4000;      // Niveau 3 : LED rouge + vibration + buzzer

// Buzzer
const int BUZZER_PIN = A3;                // Buzzer sur l'entrée analogique A3

// LED RGB (contrôle PWM)
const int LED_R_PIN = 9;                  // Rouge sur D9 (PWM)
const int LED_G_PIN = 10;                 // Vert sur D10 (PWM)
const int LED_B_PIN = 11;                 // Bleu sur D11 (PWM)
const long RGB_DEMO_INTERVAL = 50;        // Temps entre chaque changement de couleur

// Potentiomètre
const int POTENTIOMETER_PIN = A1;         // Potentiomètre sur A1

// Seuil pour basculer entre FSR et potentiomètre
const int FSR_NO_CONTACT_THRESHOLD = 300; // Si FSR < 300, utiliser le potentiomètre

// Variables pour la pression
int pressureValue = 0;                    // Valeur de pression actuelle
String pressureSource = "FSR";            // Source : "FSR" ou "POT"
bool usingPotentiometer = false;          // True si on utilise le potentiomètre

// Pour stabiliser la lecture du potentiomètre
int lastPotValue = 0;                     // Dernière valeur lue
unsigned long lastPotReadTime = 0;        // Temps de la dernière lecture
const int POT_READ_INTERVAL = 50;         // Lecture toutes les 50ms

// Variables pour stocker température et humidité
float currentTemperature = 0.0;           // Température actuelle
float currentHumidity = 0.0;              // Humidité actuelle

// Variables pour le MPU-6050 (gyroscope/accéléromètre)
const int I2C_adress_MPU = 0x68;          // Adresse I2C du MPU-6050
int16_t Accel_x, Accel_y, Accel_z;        // Valeurs d'accélération sur 3 axes
int16_t Gyro_x, Gyro_y, Gyro_z;           // Valeurs de rotation sur 3 axes
int16_t Temp_mpu_raw;                     // Température interne du MPU-6050

// Seuils pour les alertes
const float ACCEL_THRESHOLD = 5000.0;     // Seuil d'accélération (valeur brute)
const float GYRO_THRESHOLD = 300.0;       // Seuil de rotation (valeur brute)
const float TEMP_THRESHOLD = 27.0;        // Seuil de température (modifié à 27°C)

// Variables d'état pour les alertes
bool tempAlertActive = false;             // True si alerte température active
bool motionAlertActive = false;            // True si alerte mouvement active
unsigned long lastTempAlertTime = 0;      // Temps de la dernière alerte température
unsigned long lastMotionAlertTime = 0;     // Temps de la dernière alerte mouvement
const unsigned long ALERT_INTERVAL = 3000; // Délai minimum entre 2 alertes (3s)

// Valeurs de référence quand l'appareil est au repos
// Ces valeurs sont mesurées au démarrage
int16_t accel_x_rest = 16500;             // Accélération X au repos
int16_t accel_y_rest = 0;                 // Accélération Y au repos
int16_t accel_z_rest = 2800;              // Accélération Z au repos
int16_t gyro_x_rest = 128;                // Rotation X au repos
int16_t gyro_y_rest = -9;                 // Rotation Y au repos
int16_t gyro_z_rest = 0;                  // Rotation Z au repos

// Initialisation des capteurs/actionneurs
DHT dht(DHTPin, DHTTYPE);                 // Objet pour le DHT22
unsigned long previousDhtMpuMillis = 0;   // Temps de la dernière lecture DHT/MPU
unsigned long previousRgbMillis = 0;      // Temps du dernier changement de couleur RGB

// Variables pour l'animation RGB
int colorR = 0;                           // Composante rouge (0-255)
int colorG = 0;                           // Composante verte (0-255)
int colorB = 100;                         // Composante bleue (0-255)
int step = 0;                             // Étape actuelle dans l'animation
bool isAlerting = false;                  // True si une alerte est en cours

// ------------------------------------
// 2. FONCTIONS POUR LES SONS D'ALERTE
// ------------------------------------

// Fonction pour l'alerte température : bip aigu répétitif
void playTempAlertSound() {
    static unsigned long lastBeepTime = 0;  // Temps du dernier bip
    static bool beepState = false;          // État : bip ON ou OFF
    
    unsigned long currentMillis = millis(); // Temps actuel en millisecondes
    
    // Faire un bip toutes les 500ms (250ms ON, 250ms OFF)
    if (currentMillis - lastBeepTime >= 500) {
        lastBeepTime = currentMillis;
        beepState = !beepState;  // Changer l'état
        
        if (beepState) {
            tone(BUZZER_PIN, 1200, 400);  // Émettre un son à 1200Hz pendant 400ms
        } else {
            noTone(BUZZER_PIN);  // Arrêter le son
        }
    }
}

// Fonction pour l'alerte mouvement : double bip rapide
void playMotionAlertSound() {
    static unsigned long lastBeepTime = 0;  // Temps du dernier bip
    static int beepCount = 0;               // Compteur de bips
    
    unsigned long currentMillis = millis();
    
    // Double bip toutes les 800ms
    if (currentMillis - lastBeepTime >= 200) {
        lastBeepTime = currentMillis;
        beepCount++;
        
        // Faire 2 bips rapides
        if (beepCount <= 2) {
            tone(BUZZER_PIN, 800, 100);  // Bip à 800Hz pendant 100ms
        } else if (beepCount >= 4) {
            beepCount = 0;  // Réinitialiser après 4 cycles (2 bips + 2 silences)
        }
    }
}

// Fonction pour l'alerte pression : mélodie de 4 notes
void playPressureAlertSound() {
    static unsigned long lastNoteTime = 0;  // Temps de la dernière note
    static int noteIndex = 0;               // Index de la note actuelle
    static const int notes[] = {600, 700, 800, 900};  // Fréquences des 4 notes
    static const int numNotes = 4;          // Nombre de notes
    
    unsigned long currentMillis = millis();
    
    // Changer de note toutes les 300ms
    if (currentMillis - lastNoteTime >= 300) {
        lastNoteTime = currentMillis;
        
        // Jouer la note actuelle
        tone(BUZZER_PIN, notes[noteIndex], 250);
        
        // Passer à la note suivante (retour à la première après la dernière)
        noteIndex = (noteIndex + 1) % numNotes;
    }
}

// Fonction pour arrêter tous les sons
void stopAllSounds() {
    noTone(BUZZER_PIN);  // Arrêter le buzzer
}

// ------------------------------------
// 3. FONCTIONS POUR LE MPU-6050
// ------------------------------------

// Fonction pour convertir un nombre en chaîne de caractères (pour l'affichage)
char tmp_str[7];  // Tableau pour stocker la chaîne
char* convert_int16_to_str(int16_t i) {
    sprintf(tmp_str, "%6d", i);  // Convertir le nombre en texte
    return tmp_str;              // Retourner le texte
}

// Fonction pour vérifier les alertes de mouvement
void checkMotionAlerts() {
    unsigned long currentMillis = millis();  // Temps actuel
    
    // Calculer la différence entre la valeur actuelle et la valeur au repos
    // abs() donne la valeur absolue (toujours positive)
    int16_t accel_x_diff = abs(Accel_x - accel_x_rest);
    int16_t accel_y_diff = abs(Accel_y - accel_y_rest);
    int16_t accel_z_diff = abs(Accel_z - accel_z_rest);
    
    int16_t gyro_x_diff = abs(Gyro_x - gyro_x_rest);
    int16_t gyro_y_diff = abs(Gyro_y - gyro_y_rest);
    int16_t gyro_z_diff = abs(Gyro_z - gyro_z_rest);
    
    // Calculer la magnitude totale (force totale du mouvement)
    // sqrt() = racine carrée, permet de calculer la "longueur" du vecteur
    float accel_total_diff = sqrt(accel_x_diff * accel_x_diff + 
                                   accel_y_diff * accel_y_diff + 
                                   accel_z_diff * accel_z_diff);
    
    float gyro_total_diff = sqrt(gyro_x_diff * gyro_x_diff + 
                                  gyro_y_diff * gyro_y_diff + 
                                  gyro_z_diff * gyro_z_diff);
    
    // Vérifier si un mouvement dépasse les seuils
    bool accelAlert = (accel_x_diff > ACCEL_THRESHOLD || 
                       accel_y_diff > ACCEL_THRESHOLD || 
                       accel_z_diff > ACCEL_THRESHOLD ||
                       accel_total_diff > ACCEL_THRESHOLD * 1.5);
    
    bool gyroAlert = (gyro_x_diff > GYRO_THRESHOLD || 
                      gyro_y_diff > GYRO_THRESHOLD || 
                      gyro_z_diff > GYRO_THRESHOLD ||
                      gyro_total_diff > GYRO_THRESHOLD * 1.5);
    
    // Si mouvement détecté ET délai écoulé depuis la dernière alerte
    if ((accelAlert || gyroAlert) && (currentMillis - lastMotionAlertTime >= ALERT_INTERVAL)) {
        motionAlertActive = true;                 // Activer l'alerte
        lastMotionAlertTime = currentMillis;      // Mettre à jour le temps
        
        playMotionAlertSound();  // Jouer le son d'alerte
        
        // Afficher dans le moniteur série
        Serial.print("ALERTE MOUVEMENT: ");
        Serial.print("AccelDiff="); Serial.print(accel_total_diff);
        Serial.print(" | GyroDiff="); Serial.print(gyro_total_diff);
        Serial.println();
    } else if (!accelAlert && !gyroAlert) {
        motionAlertActive = false;  // Désactiver l'alerte si pas de mouvement
    }
}

// Fonction pour vérifier les alertes de température
void checkTempAlerts() {
    unsigned long currentMillis = millis();
    
    // Vérifier si la température est valide ET > 27°C
    if (!isnan(currentTemperature) && currentTemperature > TEMP_THRESHOLD) {
        // Si délai écoulé depuis la dernière alerte
        if (currentMillis - lastTempAlertTime >= ALERT_INTERVAL) {
            tempAlertActive = true;               // Activer l'alerte
            lastTempAlertTime = currentMillis;    // Mettre à jour le temps
            
            playTempAlertSound();  // Jouer le son d'alerte
            
            // Afficher dans le moniteur série
            Serial.print("ALERTE TEMPERATURE: ");
            Serial.print(currentTemperature, 1);  // 1 décimale
            Serial.println("°C");
        }
    } else {
        tempAlertActive = false;  // Désactiver l'alerte
    }
}

// ------------------------------------
// 4. FONCTIONS POUR LES ACTIONNEURS
// ------------------------------------

// Fonction pour changer la couleur de la LED RGB
void updateRgbLeds(int r, int g, int b) {
    analogWrite(LED_R_PIN, r);  // Rouge : valeur entre 0 et 255
    analogWrite(LED_G_PIN, g);  // Vert : valeur entre 0 et 255
    analogWrite(LED_B_PIN, b);  // Bleu : valeur entre 0 et 255
}

// Fonction pour faire une animation colorée avec la LED RGB
void runRgbDemo() {
    unsigned long currentMillis = millis();
    
    // Attendre le délai entre chaque changement
    if (currentMillis - previousRgbMillis < RGB_DEMO_INTERVAL) return;
    
    previousRgbMillis = currentMillis;  // Mettre à jour le temps
    
    // Changer les couleurs progressivement selon l'étape
    switch (step) {
        case 0: // Bleu foncé → Bleu clair
            colorB += 4;
            if (colorB >= 255) { colorB = 255; step = 1; }
            break;
            
        case 1: // Bleu → Cyan (ajouter du vert)
            colorG += 4;
            if (colorG >= 255) { colorG = 255; step = 2; }
            break;
            
        case 2: // Cyan → Vert clair (enlever du bleu)
            colorB -= 3;
            if (colorB <= 80) { colorB = 80; step = 3; }
            break;
            
        case 3: // Vert clair → Vert foncé (enlever du vert)
            colorG -= 3;
            if (colorG <= 120) { colorG = 120; step = 4; }
            break;
            
        case 4: // Vert foncé → Turquoise (ajouter du bleu)
            colorB += 3;
            if (colorB >= 200) { colorB = 200; step = 5; }
            break;
            
        case 5: // Turquoise → Violet foncé (enlever du vert, ajouter un peu de rouge)
            colorG -= 4;
            colorR += 2;
            if (colorG <= 40) { colorG = 40; step = 6; }
            break;
            
        case 6: // Violet foncé → Bleu foncé (enlever du rouge, ajouter du bleu)
            colorR -= 3;
            colorB += 2;
            if (colorR < 0) colorR = 0;
            if (colorB >= 100) { colorB = 100; step = 0; }
            break;
    }
    
    // Appliquer la nouvelle couleur
    updateRgbLeds(colorR, colorG, colorB);
}

// Fonction pour lire le potentiomètre de manière stable
int readStablePotentiometer() {
    unsigned long currentMillis = millis();
    
    // Lire seulement toutes les 50ms pour éviter les fluctuations
    if (currentMillis - lastPotReadTime >= POT_READ_INTERVAL) {
        lastPotReadTime = currentMillis;
        
        // Faire une moyenne de 5 lectures pour plus de stabilité
        int total = 0;
        for (int i = 0; i < 5; i++) {
            total += analogRead(POTENTIOMETER_PIN);  // Lire la valeur (0-1023)
            delay(2);  // Petit délai entre les lectures
        }
        int rawValue = total / 5;  // Calculer la moyenne
        
        // Convertir de 0-1023 à 0-5000 (plus facile à comprendre)
        lastPotValue = map(rawValue, 0, 1023, 0, 5000);
    }
    
    return lastPotValue;  // Retourner la valeur stabilisée
}

// Fonction pour lire la pression (choix entre FSR et potentiomètre)
int readPressure() {
    int fsrReading = analogRead(FSR_PIN);  // Lire le FSR (0-1023)
    
    // Si le FSR est pressé (valeur > seuil)
    if (fsrReading > FSR_NO_CONTACT_THRESHOLD) {
        pressureValue = fsrReading;  // Utiliser la valeur du FSR
        pressureSource = "FSR";       // Marquer la source
        usingPotentiometer = false;   // On n'utilise pas le potentiomètre
    } else {
        // Sinon, utiliser le potentiomètre
        pressureValue = readStablePotentiometer();  // Valeur stabilisée
        pressureSource = "POT";                     // Marquer la source
        usingPotentiometer = true;                  // On utilise le potentiomètre
    }
    
    return pressureValue;  // Retourner la valeur
}

// Fonction pour gérer les alertes de pression
void handlePressureAlerts(int pressure) {
    if (usingPotentiometer) {
        // Alertes pour le potentiomètre (0-5000)
        if (pressure > POT_HIGH_THRESHOLD) {
            // NIVEAU 3 : ROUGE + VIBRATION + BUZZER
            isAlerting = true;
            updateRgbLeds(255, 0, 0);       // LED rouge
            digitalWrite(VIBRATION_MOTOR_PIN, HIGH);  // Vibration ON
            playPressureAlertSound();       // Son d'alerte
            Serial.println("ALERTE POT NIV3: LED+VIBRO+BUZZER");
        }
        else if (pressure > POT_MED_THRESHOLD) {
            // NIVEAU 2 : ORANGE + VIBRATION
            isAlerting = true;
            updateRgbLeds(255, 100, 0);     // LED orange
            digitalWrite(VIBRATION_MOTOR_PIN, HIGH);  // Vibration ON
            stopAllSounds();                // Arrêter les sons
            Serial.println("ALERTE POT NIV2: LED+VIBRO");
        }
        else if (pressure > POT_LOW_THRESHOLD) {
            // NIVEAU 1 : JAUNE
            isAlerting = true;
            updateRgbLeds(255, 255, 0);     // LED jaune
            digitalWrite(VIBRATION_MOTOR_PIN, LOW);   // Vibration OFF
            stopAllSounds();                // Arrêter les sons
            Serial.println("ALERTE POT NIV1: LED jaune");
        }
        else {
            // PAS D'ALERTE
            isAlerting = false;
            digitalWrite(VIBRATION_MOTOR_PIN, LOW);   // Vibration OFF
            stopAllSounds();                // Arrêter les sons
            runRgbDemo();                   // Animation normale
        }
    } else {
        // Alertes pour le FSR (0-1023) - même logique
        if (pressure > PRESSURE_HIGH_THRESHOLD) {
            digitalWrite(VIBRATION_MOTOR_PIN, HIGH);
            playPressureAlertSound();
            updateRgbLeds(255, 0, 0);
        }
        else if (pressure > PRESSURE_MED_THRESHOLD) {
            digitalWrite(VIBRATION_MOTOR_PIN, HIGH);
            stopAllSounds();
            updateRgbLeds(255, 100, 0);
        }
        else if (pressure > PRESSURE_LOW_THRESHOLD) {
            digitalWrite(VIBRATION_MOTOR_PIN, LOW);
            stopAllSounds();
            updateRgbLeds(255, 255, 0);
        }
        else {
            isAlerting = false;
            digitalWrite(VIBRATION_MOTOR_PIN, LOW);
            stopAllSounds();
            runRgbDemo();
        }
    }
}

// Fonction pour déterminer le niveau d'alerte (0-3)
int getAlertLevel(int pressure) {
    if (usingPotentiometer) {
        if (pressure > POT_HIGH_THRESHOLD) return 3;
        else if (pressure > POT_MED_THRESHOLD) return 2;
        else if (pressure > POT_LOW_THRESHOLD) return 1;
        else return 0;
    } else {
        if (pressure > PRESSURE_HIGH_THRESHOLD) return 3;
        else if (pressure > PRESSURE_MED_THRESHOLD) return 2;
        else if (pressure > PRESSURE_LOW_THRESHOLD) return 1;
        else return 0;
    }
}

// ------------------------------------
// 5. SETUP : INITIALISATION AU DÉMARRAGE
// ------------------------------------
void setup() {
    // Démarrer la communication série pour le débogage
    Serial.begin(9600);
    Serial.println("--- Système Multi-Capteurs & Actionneurs Initialisation ---");
    Serial.println("Potentiomètre: A1 (0-5000)");
    Serial.println("FSR: A0 (0-1023)");
    Serial.println("Seuil bascule FSR->POT: FSR < 300");
    Serial.print("Seuils MPU-6050: Accel="); Serial.print(ACCEL_THRESHOLD);
    Serial.print(" | Gyro="); Serial.print(GYRO_THRESHOLD);
    Serial.print(" | Temp="); Serial.println(TEMP_THRESHOLD);

    Wire.begin();  // Démarrer la communication I2C
    
    // Initialiser l'écran OLED
    u8g2.begin();
    
    // Initialiser le capteur DHT22
    dht.begin();
    
    // Configurer les broches en sortie ou entrée
    pinMode(VIBRATION_MOTOR_PIN, OUTPUT);  // Moteur : sortie
    pinMode(BUZZER_PIN, OUTPUT);           // Buzzer : sortie
    pinMode(FSR_PIN, INPUT);               // FSR : entrée
    pinMode(POTENTIOMETER_PIN, INPUT);     // Potentiomètre : entrée
    
    // LED RGB : sorties PWM
    pinMode(LED_R_PIN, OUTPUT);
    pinMode(LED_G_PIN, OUTPUT);
    pinMode(LED_B_PIN, OUTPUT);
    
    // Lire une première valeur du potentiomètre
    readStablePotentiometer();
    
    // Initialiser le MPU-6050
    Wire.beginTransmission(I2C_adress_MPU);
    Wire.write(0x6B);  // Registre de contrôle
    Wire.write(0);     // Activer le MPU-6050
    byte status = Wire.endTransmission(true);
    
    // Vérifier si le MPU-6050 est détecté
    if (status != 0) {
        Serial.println("Erreur: MPU-6050 non detecté!");
    }
    
    // Calibration : mesurer les valeurs au repos
    delay(100);
    for (int i = 0; i < 10; i++) {
        Wire.beginTransmission(I2C_adress_MPU);
        Wire.write(0x3B);  // Registre de données
        Wire.endTransmission(false);
        Wire.requestFrom(I2C_adress_MPU, 7*2, true);  // Lire 14 octets
        
        // Lire les données dans l'ordre
        Accel_x = Wire.read()<<8 | Wire.read();
        Accel_y = Wire.read()<<8 | Wire.read();
        Accel_z = Wire.read()<<8 | Wire.read();
        Temp_mpu_raw = Wire.read()<<8 | Wire.read();
        Gyro_x = Wire.read()<<8 | Wire.read();
        Gyro_y = Wire.read()<<8 | Wire.read();
        Gyro_z = Wire.read()<<8 | Wire.read();
        
        delay(10);  // Petit délai entre les lectures
    }
    
    // Enregistrer les valeurs de repos (dernière lecture)
    accel_x_rest = Accel_x;
    accel_y_rest = Accel_y;
    accel_z_rest = Accel_z;
    gyro_x_rest = Gyro_x;
    gyro_y_rest = Gyro_y;
    gyro_z_rest = Gyro_z;
    
    Serial.println("Calibration terminée. Valeurs au repos:");
    Serial.print("Accel: "); Serial.print(accel_x_rest); Serial.print(", ");
    Serial.print(accel_y_rest); Serial.print(", "); Serial.println(accel_z_rest);
    Serial.print("Gyro: "); Serial.print(gyro_x_rest); Serial.print(", ");
    Serial.print(gyro_y_rest); Serial.print(", "); Serial.println(gyro_z_rest);

    delay(1000);  // Attendre 1 seconde avant de commencer
}

// ------------------------------------
// 6. LOOP : BOUCLE PRINCIPALE
// ------------------------------------
void loop() {
    unsigned long currentMillis = millis();  // Temps actuel
    
    // ÉTAPE 1 : Lire la pression (FSR ou potentiomètre)
    int currentPressure = readPressure();
    
    // ÉTAPE 2 : Gérer les alertes de pression
    handlePressureAlerts(currentPressure);
    
    // ÉTAPE 3 : Lecture périodique des capteurs DHT et MPU (toutes les 2 secondes)
    if (currentMillis - previousDhtMpuMillis >= DHT_MPU_INTERVAL) {
        previousDhtMpuMillis = currentMillis;
        
        // Lecture du MPU-6050
        Wire.beginTransmission(I2C_adress_MPU);
        Wire.write(0x3B);  // Registre de données
        Wire.endTransmission(false);
        Wire.requestFrom(I2C_adress_MPU, 7*2, true);
        
        // Lire les données dans l'ordre
        Accel_x = Wire.read()<<8 | Wire.read();
        Accel_y = Wire.read()<<8 | Wire.read();
        Accel_z = Wire.read()<<8 | Wire.read();
        Temp_mpu_raw = Wire.read()<<8 | Wire.read();
        Gyro_x = Wire.read()<<8 | Wire.read();
        Gyro_y = Wire.read()<<8 | Wire.read();
        Gyro_z = Wire.read()<<8 | Wire.read();
        
        // Lecture du DHT22
        float h = dht.readHumidity();     // Humidité
        float t = dht.readTemperature();  // Température
        
        // Stocker pour l'affichage
        currentHumidity = h;
        currentTemperature = t;
        
        // ÉTAPE 4 : Vérifier les alertes
        checkTempAlerts();     // Alerte température
        checkMotionAlerts();   // Alerte mouvement
        
        // ÉTAPE 5 : Afficher les données dans le moniteur série
        Serial.print("STATUT: Pression="); Serial.print(currentPressure);
        Serial.print(" | Source="); Serial.print(pressureSource);
        Serial.print(" | Niveau:");
        
        int alertLevel = getAlertLevel(currentPressure);
        Serial.print(alertLevel);
        
        // Calculer les différences pour le débogage
        int16_t accel_x_diff = abs(Accel_x - accel_x_rest);
        int16_t accel_y_diff = abs(Accel_y - accel_y_rest);
        int16_t accel_z_diff = abs(Accel_z - accel_z_rest);
        int16_t gyro_x_diff = abs(Gyro_x - gyro_x_rest);
        int16_t gyro_y_diff = abs(Gyro_y - gyro_y_rest);
        int16_t gyro_z_diff = abs(Gyro_z - gyro_z_rest);
        
        Serial.print(" | AccelDiff="); Serial.print(accel_x_diff); Serial.print(",");
        Serial.print(accel_y_diff); Serial.print(","); Serial.print(accel_z_diff);
        Serial.print(" | GyroDiff="); Serial.print(gyro_x_diff); Serial.print(",");
        Serial.print(gyro_y_diff); Serial.print(","); Serial.print(gyro_z_diff);
        Serial.print(" | T_MPU="); Serial.print(Temp_mpu_raw/340.00+36.53);
        
        if (!isnan(h) && !isnan(t)) {
            Serial.print(" | Hum="); Serial.print(h);
            Serial.print(" | Temp="); Serial.print(t);
        }
        
        Serial.println();
    }
    
    // ===================================================================
    // 7. AFFICHAGE SUR L'ÉCRAN OLED
    // ===================================================================
    u8g2.firstPage();
    do {
        // Police pour le texte principal
        u8g2.setFont(u8g2_font_ncenB08_tr);
        
        // Ligne 1 : Pression et source
        u8g2.drawStr(0, 10, "Pression:");
        u8g2.setCursor(65, 10);
        u8g2.print(currentPressure);   // Valeur de pression
        u8g2.setCursor(100, 10);
        u8g2.print(pressureSource);    // FSR ou POT
        
        // Ligne de séparation
        u8g2.drawLine(0, 12, 128, 12);
        
        // Ligne 2 : Température et humidité
        u8g2.setCursor(0, 25);
        u8g2.print("T:");
        u8g2.setCursor(15, 25);
        if (!isnan(currentTemperature)) {
            u8g2.print(currentTemperature, 1);  // Température avec 1 décimale
            u8g2.print("C");
        } else {
            u8g2.print("---");  // Si erreur de lecture
        }
        
        u8g2.setCursor(60, 25);
        u8g2.print("H:");
        u8g2.setCursor(75, 25);
        if (!isnan(currentHumidity)) {
            u8g2.print(currentHumidity, 0);  // Humidité sans décimale
            u8g2.print("%");
        } else {
            u8g2.print("---");
        }
        
        // Ligne de séparation supplémentaire
        u8g2.drawLine(0, 30, 128, 30);
        
        // Police plus grande pour les alertes
        u8g2.setFont(u8g2_font_ncenB10_tr);
        
        // Affichage des alertes par ordre de priorité
        if (motionAlertActive) {
            // 1. Alerte mouvement (priorité la plus haute)
            u8g2.drawStr(0, 45, "MOUVEMENT!");
            u8g2.drawStr(0, 60, "Deviation");
        }
        else if (tempAlertActive) {
            // 2. Alerte température
            u8g2.drawStr(0, 45, "TEMP. ELEVEE");
            u8g2.drawStr(0, 60, "> 27°C!");  // Changé à 27°C
        }
        else {
            // 3. Alertes de pression (seulement si pas d'autres alertes)
            int alertLevel = getAlertLevel(currentPressure);
            
            if (alertLevel == 3) {
                u8g2.drawStr(0, 45, "DANGER NIV3!");
                u8g2.drawStr(0, 60, "LED+VIBRO");
            }
            else if (alertLevel == 2) {
                u8g2.drawStr(0, 45, "ALERTE NIV2");
                u8g2.drawStr(0, 60, "LED+VIBRO");
            }
            else if (alertLevel == 1) {
                u8g2.drawStr(0, 45, "ATTENTION");
                u8g2.drawStr(0, 60, "NIV1: LED");
            }
            else {
                u8g2.drawStr(0, 45, "SYSTEME OK");
                u8g2.drawStr(0, 60, "Pression");
            }
        }
        
    } while ( u8g2.nextPage() );
    // ===================================================================
}