// ==== Pin Configuration ====
const int dacPin = 25;       
const int adcPin = 36;       
const int ledPin = 2;        
const int button_pin = 15;
const int button_increase_pin = 5; 
const int button_decrease_pin = 18; 
const int button_break_pin = 4; 

// ==== Constants ====
const int maxDACValue = 255;       
const float refVoltage = 3.3;      
const float adcMax = 4095.0;       
const float voltageStep = 0.1;    
const float defaultCruiseVoltage = 1.8; 
const float throttleCutoffVoltage = 2.8;

// ==== Variables ====
volatile bool ledState = false;    
float currentTargetVoltage = defaultCruiseVoltage; // Track absolute target, not an offset
unsigned long lastButtonPress = 0; // For debouncing
const unsigned long debounceDelay = 200; // 200ms between button reads

// ==== Function Declarations ====
void Task_PrintStatus(void *pvParameters);
void cruise_control(float voltage);
void IRAM_ATTR emergency_brake_interrupt(); // Interrupt in RAM for speed

// ==== Setup ====
void setup() {
  Serial.begin(115200);
  pinMode(dacPin, OUTPUT);
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, LOW);
  
  pinMode(button_pin, INPUT_PULLUP);
  pinMode(button_increase_pin, INPUT_PULLUP);
  pinMode(button_decrease_pin, INPUT_PULLUP);
  pinMode(button_break_pin, INPUT_PULLUP);

  // Attach a Hardware Interrupt to the brake. 
  // This guarantees INSTANT execution the moment the pin goes LOW.
  attachInterrupt(digitalPinToInterrupt(button_break_pin), emergency_brake_interrupt, FALLING);

  delay(500);
  Serial.println("System ready.");

  // Dedicated thread for printing (leaves core 1 entirely for control loop)
  xTaskCreatePinnedToCore(Task_PrintStatus, "Print Status", 4096, NULL, 1, NULL, 0);
  
  // Notice: The 'cruise' FreeRTOS task was removed. We will update the DAC instantly instead.
}

// ==== Multimeter Function ====
float multimeter() {
  int adcValue = analogRead(adcPin);
  float measuredVoltage = (adcValue / adcMax) * 5.0 * 1.15; 
  return measuredVoltage;
}

// ==== Cruise Control DAC Output ====
void cruise_control(float voltage) {
  // Clamp absolute values
  if (voltage < 0.0) voltage = 0.0;
  if (voltage > refVoltage) voltage = refVoltage;  
  
  // Cleaner float math for DAC mapping
  int dacValue = (int)((voltage / refVoltage) * maxDACValue);
  dacWrite(dacPin, dacValue);
}

// ==== Cutoff Logic ====
void cutoff() {
  ledState = false;
  digitalWrite(ledPin, LOW);
  cruise_control(0); // Instantly drop throttle
}

// ==== HARDWARE INTERRUPT FOR BRAKES ====
// This runs the microsecond the brake is pulled, regardless of what the main loop is doing.
void IRAM_ATTR emergency_brake_interrupt() {
  ledState = false;
  digitalWrite(ledPin, LOW);
  dacWrite(dacPin, 0); // Directly write to DAC for maximum speed
}

// ==== Print Thread ====
void Task_PrintStatus(void *pvParameters) {
  while (true) {
    Serial.printf("Measured: %.3f V | Target: %.3f V | Cruise: %s\n", 
                  multimeter(), currentTargetVoltage, ledState ? "ON" : "OFF");
    vTaskDelay(500 / portTICK_PERIOD_MS); 
  }
}

// ==== Main Control Loop ====
void loop() {
  unsigned long currentMillis = millis();

  // 1. Throttle Cutoff (Highest priority in loop)
  if (multimeter() > throttleCutoffVoltage) {
    if (ledState == true) { // Only call cutoff if it's actually on
        cutoff();
    }
  }

  // 2. Non-Blocking Button Handling
  if (currentMillis - lastButtonPress > debounceDelay) {
    
    // Toggle Cruise On/Off
    if (digitalRead(button_pin) == LOW) {
      ledState = !ledState;
      if (ledState) {
        digitalWrite(ledPin, HIGH);
        currentTargetVoltage = defaultCruiseVoltage; // Reset to default when turned on
        cruise_control(currentTargetVoltage);
      } else {
        cutoff();
      }
      lastButtonPress = currentMillis;
    }
    
    // Increase Speed
    else if (digitalRead(button_increase_pin) == LOW && ledState == true) {
      currentTargetVoltage += voltageStep;
      if (currentTargetVoltage > refVoltage) currentTargetVoltage = refVoltage; // Clamp
      cruise_control(currentTargetVoltage); // Update instantly
      lastButtonPress = currentMillis;
    }
    
    // Decrease Speed
    else if (digitalRead(button_decrease_pin) == LOW && ledState == true) {
      currentTargetVoltage -= voltageStep;
      if (currentTargetVoltage < 0.0) currentTargetVoltage = 0.0; // Clamp
      cruise_control(currentTargetVoltage); // Update instantly
      lastButtonPress = currentMillis;
    }
  }
  
  // The loop has no delays! It runs millions of times a second, 
  // constantly checking the throttle ADC to ensure rapid response.
}