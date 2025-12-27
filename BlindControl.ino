/*
Stepper motor blinds control for art exhibit in Berlin
Made for: Nadia B
Written by: Dylan R
2025
*/

#include <EEPROM.h>        //Non-volatile memory used for storing the blind positions when paused
#include <AccelStepper.h>  //Stepper motor driver library to handle multiple motors
#include <MultiStepper.h>

#define CLOSED 550
#define OPEN 0

const int startButton = 7;       //Start show button pin
const int pauseButton = 8;       //Pause show button pin
const int rotationLimit = 551;  //Rotation limit in pulses, if the offset from home is ever greater than this, the system will fault
bool showSerialStatus = false;   //Whether or not to output the show status to serial, motors very briefly stop when the serial is being used.

int buttonStatePrevious = LOW;                    //Used for storing the previous button state (only for pause button)
unsigned long minButtonLongPressDuration = 1000;  // Time we wait before we see the press as a long press
unsigned long buttonLongPressMillis;              // Time in ms when we the button was pressed
bool buttonStateLongPress = false;                // True if it is a long press
const int intervalButton = 50;                    // Time between two readings of the button state
unsigned long previousButtonMillis;               // Timestamp of the latest reading
unsigned long buttonPressDuration;                // Time the button is pressed in ms

unsigned long showStartMillis = 0;  //Variable used for keeping track of the current show loop start time in milliseconds used for calculating when to move blinds
unsigned long currentMillis = 0;    //Variable used for storing the
bool showRunning = false;
bool showPaused = false;
int movementProgramIndex = 0;
bool gracefulShutdown = false;
bool homingRequired = false;
bool firstPowerup = true;
bool homingInProgress = false;
bool pauseDecelerationInProgress = false;
int EEPROMAddress = 0;       //Used as a helper variable when saving and loading values stored in EEPROM
long recoveredPosition = 0;  //Used as a helper variable when saving and loading values stored in EEPROM

struct Movement {
  int blind;                   //The blind to move
  unsigned long movementTime;  //The time in which to start the movement (milliseconds from the show start time)
  int target;                 //The target absolute position
};

//Initalize each blind struct with the settings for each blind
AccelStepper motors[] = {
  //{Pretty Name, DirectionPin, PulsePin},
  { AccelStepper::DRIVER, 31, 30 }, //1
  { AccelStepper::DRIVER, 33, 24 }, //2
  { AccelStepper::DRIVER, 27, 26 }, //3
  { AccelStepper::DRIVER, 23, 22 }, //4
  { AccelStepper::DRIVER, 29, 28 }, //5
};

const int motorArraySize = 5;

//The full movement program which loops
Movement movementProgram[] = {
  /*
  {Blind Number (1-5), Movement Time, Target Absolute Position (In Pulses)},
  */
  { 4, 30000, CLOSED },
  { 3, 30000, CLOSED },
  { 4, 60000, OPEN },
  { 3, 90000, OPEN },
  { 1, 105000, CLOSED },
  { 2, 105000, CLOSED },
  { 1, 133000, OPEN },
  { 2, 163000, OPEN },
  { 1, 180000, CLOSED },
  { 2, 195000, CLOSED },
  { 3, 210000, CLOSED },
  { 4, 240000, CLOSED },
  { 5, 240000, CLOSED },

  //5 Second Wave
  { 1, 300000, OPEN },
  { 2, 305000, OPEN },
  { 3, 310000, OPEN },
  { 4, 315000, OPEN },
  { 5, 320000, OPEN },

  //1 Second Wave
  { 5, 325000, CLOSED },
  { 4, 326000, CLOSED },
  { 3, 327000, CLOSED },
  { 2, 328000, CLOSED },
  { 1, 329000, CLOSED },

  //All Open At Same Time
  { 1, 344000, OPEN },
  { 2, 344000, OPEN },
  { 3, 344000, OPEN },
  { 4, 344000, OPEN },
  { 5, 344000, OPEN },

  { 5, 374000, OPEN },

};
const int movementProgramArraySize = sizeof(movementProgram) / sizeof(movementProgram[0]);

void initialiseBlinds() {
  for (int i = 0; i < motorArraySize; i++) {
    motors[i].setMaxSpeed(250);
    motors[i].setAcceleration(200);
    Serial.print("Blind: ");
    Serial.print(i);
    Serial.println(" Initalized...");
  }
}

void pauseShow() {
  showRunning = false;
  showPaused = true;
  Serial.println("Show Paused!");
  Serial.println("Stopping Motors...");
  for (int i = 0; i < motorArraySize; i++) {
    motors[i].stop();
  }
  while (true) {
    pauseDecelerationInProgress = false;
    for (int i = 0; i < motorArraySize; i++) {
      motors[i].run();
      if (motors[i].isRunning()){
        pauseDecelerationInProgress = true;
      }
    }
    if (pauseDecelerationInProgress == false){
      break;
    }
  }
  Serial.println("Saving blind positions...");
  EEPROMAddress = 1;
  for (int i = 0; i < motorArraySize; i++) {
    EEPROM.put(EEPROMAddress, motors[i].currentPosition());
    EEPROMAddress += sizeof(long);  // move to next 2-byte slot
  }
  EEPROM.update(0, 1);  //Tell the memory there was a successful graceful shutdown
  gracefulShutdown = true;
  Serial.println("Blind positions saved to EEPROM!");
  Serial.println("Ready for power off");
}

void fault() {
  while (true) {
    Serial.println("System FAULT!");
    Serial.println("Restart required!");
    delay(5000);
  }
}

void checkForFaults() {
  for (int i = 0; i < motorArraySize; i++) {
    if (motors[i].currentPosition() > rotationLimit || motors[i].currentPosition() < 0) {
      Serial.println("FAULT!");
      Serial.print("Motor ");
      Serial.print(i + 1);
      Serial.print(": position of ");
      Serial.print(motors[i].currentPosition());
      Serial.println(" is outside of allowable range!");
      fault();
    }
  }
}

void restoreBlindsToHome() {
  EEPROMAddress = 1;
  for (int i = 0; i < motorArraySize; i++) {
    EEPROM.get(EEPROMAddress, recoveredPosition);
    motors[i].setCurrentPosition(recoveredPosition);
    motors[i].moveTo(0);
    EEPROMAddress += sizeof(long);  // move to next 2-byte slot
    Serial.print("Blind ");
    Serial.print(i);
    Serial.print(": Saved Offset = ");
    Serial.println(recoveredPosition);
  }
  Serial.println("Homing in progress...");
  while (true) {
    homingInProgress = false;
    for (int i = 0; i < motorArraySize; i++) {
      motors[i].run();
      if (motors[i].isRunning() == true) {
        homingInProgress = true;
      }
    }
    if (homingInProgress == false) {
      Serial.println("Homing complete!");
      break;
    }
  }
}

void checkForPause() {
  if (firstPowerup == false && showRunning == true) {
    if (currentMillis - previousButtonMillis > intervalButton) {

      int buttonState = digitalRead(pauseButton);

      if (buttonState == LOW && buttonStatePrevious == HIGH && !buttonStateLongPress) {
        buttonLongPressMillis = currentMillis;
        buttonStatePrevious = LOW;
      }

      buttonPressDuration = currentMillis - buttonLongPressMillis;

      if (buttonState == LOW && !buttonStateLongPress && buttonPressDuration >= minButtonLongPressDuration) {
        buttonStateLongPress = true;
        pauseShow();
      }

      if (buttonState == HIGH && buttonStatePrevious == LOW) {
        buttonStatePrevious = HIGH;
        buttonStateLongPress = false;

        if (buttonPressDuration < minButtonLongPressDuration) {
        }
      }

      // store the current timestamp in previousButtonMillis
      previousButtonMillis = currentMillis;
    }
  }
}

void startShow() {
  Serial.println("Starting show...");
  if (firstPowerup == true) {
    if (gracefulShutdown == false) {
      Serial.println("WARNING: Blind positions unknown due to non-graceful shutdown!");
      Serial.println("ACTION REQUIRED: Manual homing must be completed by setting all blinds to the starting 'closed' position");
      Serial.println("Hold the start button for 3 seconds to dismiss this message and start the show!");
      delay(2000);
      if (digitalRead(startButton) == LOW) {
        Serial.println("Homing warning message dismissed!");
      } else {
        return;
      }
    }
  }

  if (gracefulShutdown == true) {
    restoreBlindsToHome();
  }

  firstPowerup = false;
  showPaused = false;
  currentMillis = millis();
  showStartMillis = currentMillis;
  showRunning = true;
  EEPROM.update(0, 0);  //Motors will move, if there was a "graceful shutdown" remove it now
  gracefulShutdown = false;
  movementProgramIndex = 0;
  Serial.println("Show Started!");
}

void checkForShowStart() {
  if (showRunning == false) {
    if (digitalRead(startButton) == LOW) {
      delay(500);
      if (digitalRead(startButton) == LOW) {
        startShow();
      }
    }
  }
}


void checkForBlindMotionStart() {
  if ((currentMillis - showStartMillis) >= movementProgram[movementProgramIndex].movementTime) {
    if (showSerialStatus == true) {
      Serial.println("----------------------");
      Serial.print("Movement Time: ");
      Serial.println(movementProgram[movementProgramIndex].movementTime);
      Serial.print("Blind: ");
      Serial.println(movementProgram[movementProgramIndex].blind);
      Serial.print("Target (Abs Position): ");
      Serial.println(movementProgram[movementProgramIndex].target);
    }
    motors[(movementProgram[movementProgramIndex].blind - 1)].moveTo(movementProgram[movementProgramIndex].target);
    movementProgramIndex++;
    if (movementProgramIndex == (movementProgramArraySize)) {
      Serial.println("Movement program end, looping!");
      showStartMillis = currentMillis;
      movementProgramIndex = 0;
    }
  }
}

void setup() {
  delay(1000);
  Serial.begin(9600);
  delay(500);
  Serial.println("");
  Serial.println("Stepper Motor Blinds Control");
  Serial.println("----------------------------");
  delay(1000);
  Serial.println("Initialising buttons...");
  pinMode(startButton, INPUT_PULLUP);
  pinMode(pauseButton, INPUT_PULLUP);
  delay(1000);
  Serial.println("Initialising blinds...");
  initialiseBlinds();
  delay(1000);
  Serial.println("Checking if system was shutdown properly...");
  delay(1000);
  if (EEPROM.read(0) == 1) {
    Serial.println("System was shutdown correctly! Motors will automatically home when the show is started!");
    gracefulShutdown = true;
  } else {
    Serial.println("System was shutdown INCORRECTLY! Manual homing required!!");
    gracefulShutdown = false;
  }
  delay(1000);
}

void loop() {
  currentMillis = millis();
  for (int i = 0; i < motorArraySize; i++) {
    motors[i].run();
  }

  if (showRunning) {
    checkForFaults();
    checkForBlindMotionStart();
    checkForPause();
  } else {
    checkForShowStart();
  }
}
