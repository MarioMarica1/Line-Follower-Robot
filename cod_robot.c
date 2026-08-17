// --- Configurare Motoare ---
const int IN1 = 5; 
const int IN2 = 9;
const int IN3 = 6; 
const int IN4 = 10;

// --- Configurare Senzori ---
const int numSensors = 8;
const int sensorPins[numSensors] = {A0, A1, A2, A3, A4, A5, A6, A7};

int minValues[numSensors];
int maxValues[numSensors];

// --- PID ---
float Kp = 0.075;        // Crescut pentru reactie mai rapida
float Ki = 0.0003;      // Redus pentru a evita oscilarea
float Kd = 1.5;    
int lastError = 0;
long integral = 0;
int lastKnownPosition = 3500;
int lastActiveSensor = 4; // default centru

// --- Viteza ---
const int baseSpeed = 92;      
const int maxSpeed = 255;      

// --- Stare viraj ascutit ---
bool inSharpTurn = false;
int sharpTurnDirection = 0;
unsigned long sharpTurnStart = 0;
const unsigned long SHARP_TURN_TIMEOUT = 1000;

struct LineData {
  int position;
  bool found;
  bool hardLeft;
  bool hardRight;
};

int detectSharpTurn() {
  int leftCount = 0;
  int rightCount = 0;

  for (int i = 5; i <= 7; i++) {
    if (getSensorValue(i) > 400) leftCount++;
    else break;
  }

  for (int i = 2; i >= 0; i--) {
    if (getSensorValue(i) > 400) rightCount++;
    else break;
  }

  if (leftCount >= 3) return -1;
  if (rightCount >= 3) return +1;
  return 0;
}

bool handleSharpTurn() {
  int centerActivity = 0;
  for (int i = 2; i <= 5; i++) {
    if (getSensorValue(i) > 300) centerActivity++;
  }

  if (centerActivity >= 2) {
    inSharpTurn = false;
    integral = 0;
    return false;
  }

  if (millis() - sharpTurnStart > SHARP_TURN_TIMEOUT) {
    inSharpTurn = false;
    integral = 0;
    return false;
  }

  const int pivotFast = 90;
  const int pivotSlow = -35;

  if (sharpTurnDirection == -1) {
    setMotors(pivotSlow, pivotFast);
  } else {
    setMotors(pivotFast, pivotSlow);
  }

  return true;
}

void setup() {
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(13, OUTPUT);

  for (int i = 0; i < numSensors; i++) {
    pinMode(sensorPins[i], INPUT);
    minValues[i] = 1023; 
    maxValues[i] = 0;
  }
  
  digitalWrite(13, HIGH);
  unsigned long startTime = millis();
  while (millis() - startTime < 6000) {
    for (int i = 0; i < numSensors; i++) {
      int val = analogRead(sensorPins[i]);
      if (val < minValues[i]) minValues[i] = val;
      if (val > maxValues[i]) maxValues[i] = val;
    }
  }
  
  digitalWrite(13, LOW);
  delay(2000);
}

void loop() {
  if (inSharpTurn) {
    handleSharpTurn();
    return;
  }

  LineData line = readLine();

  int sharpDir = detectSharpTurn();
  if (sharpDir != 0) {
    setMotors(30, 30);
    delay(50);
    inSharpTurn = true;
    sharpTurnDirection = sharpDir;
    sharpTurnStart = millis();
    return;
  }

  if (!line.found) {
    recoverLine();
    integral = 0; 
    return;
  }

  int error = line.position - 3500;
  int derivative = error - lastError;
  
  integral += error;
  integral = constrain(integral, -8000, 8000); 

  int correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  int speedDrop = map(constrain(abs(error), 0, 3500), 0, 3500, 0, 40);
  int targetSpeed = baseSpeed - speedDrop;

  int leftMotorSpeed  = targetSpeed + correction;
  int rightMotorSpeed = targetSpeed - correction;

  setMotors(leftMotorSpeed, rightMotorSpeed);
  
  lastError = error;
  lastKnownPosition = line.position;
}

LineData readLine() {
  LineData data;
  long weightedSum = 0;
  long sum = 0;
  int activeSensors = 0;

  for (int i = 0; i < numSensors; i++) {
    int val = getSensorValue(i); 

    if (val > 200) {
      activeSensors++;
      lastActiveSensor = i;
    }

    weightedSum += (long)val * ((numSensors - 1 - i) * 1000);
    sum += val;
  }

  data.found = (activeSensors > 0 && sum > 150);
  
  if (data.found) {
    data.position = weightedSum / sum;
  } else {
    data.position = lastKnownPosition;
  }

  data.hardLeft  = (getSensorValue(7) > 500 || getSensorValue(6) > 700);
  data.hardRight = (getSensorValue(0) > 500 || getSensorValue(1) > 700);

  return data;
}

int getSensorValue(int i) {
  int raw = analogRead(sensorPins[i]);
  int val = map(raw, minValues[i], maxValues[i], 0, 1000);
  return constrain(val, 0, 1000);
}

void recoverLine() {
  if (lastActiveSensor >= 4) {
    // Ultimul senzor activ a fost in stanga -> viram stanga
    setMotors(-30, 50);
  } else {
    // Ultimul senzor activ a fost in dreapta -> viram dreapta
    setMotors(50, -30);
  }
}

void setMotors(int left, int right) {
  left = left * 0.74;

  left  = constrain(left,  -maxSpeed, maxSpeed);
  right = constrain(right, -maxSpeed, maxSpeed);
  
  driveMotor(IN1, IN2, left);
  driveMotor(IN4, IN3, right);
}

void driveMotor(int p1, int p2, int spd) {
  if (spd >= 0) {
    analogWrite(p1, spd);
    analogWrite(p2, 0);
  } else {
    analogWrite(p1, 0);
    analogWrite(p2, -spd);
  }
}
