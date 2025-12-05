#include <LiquidCrystal_I2C.h>
#include <math.h>
#include <Wire.h>
#include <SoftwareSerial.h> // Added for Bluetooth

// RX = Pin 2, TX = Pin 3
SoftwareSerial BTSerial(2, 3); 

// initialize the library by associating any needed LCD interface pin
// with the arduino pin number it is connected to
LiquidCrystal_I2C lcd(0x27, 16, 2);

const int trigPin1 = 7;
const int echoPin1 = 8;
const int trigPin2 = 11; // second sensor
const int echoPin2 = 12; 

//Trigger button for data recording
const int button = 4;
bool prevButtonState = HIGH;

long duration;
float distance;

float speed = 0.0f;
float time = 0;

// creating the Kalman state
static bool kf_inited = false; // dont start until first good measurement
static float current_position_cm = 0.0f; // estimated position in cm
static float current_velocity_cms = 0.0f; // estimated velocity cm/s

//create coviarance matrix P for our uncertainty
// [P00 001]
// [P10 P11]
static float position_uncertainty = 100.0f; // position variance
static float velocity_uncertainty = 100.0f; // velocity variance
static float pos_vel_covariance = 0.0f; // position to velocity covariance
static float vel_pos_covariance = 0.0f; // velocity to position covariance

//these are for tuning the filter
static float sensor_noise_strength = 0.15f; // measurement noise when sensor is standing still, change for calibration
// this tells the filter objects dont change speed instantly 
// it tunes down spikes
static float acceleration_noise_strength = 5.0f; 

//used to track real time
static unsigned long last_us = 0; //keeps track of last time the KF was updated in microseconds

// basic prefilter to help kalman filter.
static float prefilter_reading_oldest = NAN;
static float prefilter_reading_middle = NAN;
static float prefilter_reading_newest = NAN;

// prefilter function
static inline float median3(float a, float b, float c){
  // sort the 3 values and return the middle value
  if (a > b){float t=a; a=b; b=t;}
  if (b > c){float t=b; b=c; c=t;}
  if (a > b){float t=a; a=b; b=t;}
  return b;
}

float distanceRead(int trig, int echo){
  digitalWrite(trig, LOW);
  delayMicroseconds(2); 

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  // Timeout set to 30ms (approx 500cm) to prevent long lags
  duration = pulseIn(echo, HIGH, 30000UL);
  if (duration == 0){
    return NAN;
  }

  distance = (duration * 0.0343f) * 0.5f;
  
  // Basic check for sensor physics, since sensor is limited to 400cm
  if (distance > 400 || distance <= 0) return NAN;
  
  return distance;
}

// kalman filter initialization 
static inline void kfInit(float sensor_measurement_cm){
  current_position_cm = sensor_measurement_cm; //first trusted distance
  current_velocity_cms = 0.0f; // initial velocity 0
  position_uncertainty = 100.0f;  // start with high uncertainty
  pos_vel_covariance = 0.0f;
  vel_pos_covariance = 0.0f;
  velocity_uncertainty = 100.0f; // start with high uncertainty
  kf_inited = true; // turn filter on
}

//function for updating the kalman filter, sensor_measurement_cm = prefilterement measurement, dt = seconds since last update
// have_measurement = true if sensor_measurement_cm is valid and NAN, if not we make prediction
static inline void kfUpdate(float sensor_measurement_cm, float dt, bool have_measurement){
  // A = constant velocity physics model
  const float model_A_00 = 1.0f;
  const float model_A_01 = dt;

  // we process noise Q from acceleration sigma_a
  // create acceleration uncertainty matrix, because constant velocity is not true in real world so we add some of that in.
  const float dt2 = dt*dt;
  const float dt3 = dt2*dt;
  const float dt4 = dt2*dt2;
  const float accel_variance = acceleration_noise_strength * acceleration_noise_strength;

  // uncertainty about acceleration
  const float accel_noise_to_position = 0.25f * dt4 * accel_variance;
  const float accel_noise_to_pos_vel = 0.5f * dt3 * accel_variance;
  const float accel_noise_to_vel_pos = accel_noise_to_pos_vel;
  const float accel_noise_to_velocity = dt2 * accel_variance;

  // predict the state
  const float predicted_position = model_A_00 * current_position_cm + model_A_01 * current_velocity_cms; // predicted position = constant velociy * position + time * velocity
  const float predicted_velocity = current_velocity_cms; // predicted velocity is our current constant velocity 

  // Predict covariance Pp = A*P*A^T + Q
  // temp variables used for math
  const float temp_cov_00 = model_A_00 * position_uncertainty + model_A_01 * vel_pos_covariance;
  const float temp_cov_01 = model_A_00 * pos_vel_covariance + model_A_01 * velocity_uncertainty;
  const float temp_cov_10 = vel_pos_covariance;
  const float temp_cov_11 = velocity_uncertainty;

  // add the uncertainty about acceleration into our old uncertainty 
  float predicted_position_uncertainty = temp_cov_00 * model_A_00 + temp_cov_01 * model_A_01 + accel_noise_to_position;
  float predicted_pos_vel_covariance = temp_cov_01 + accel_noise_to_pos_vel;
  float predicted_vel_pos_covariance = temp_cov_10 * model_A_00 + temp_cov_11 * model_A_01 + accel_noise_to_pos_vel;
  float predicted_velocity_uncertainty = temp_cov_11 + accel_noise_to_velocity;

  // UPDATE step, use sensor's data to correct our prediction 
  float corrected_position = predicted_position;
  float corrected_velocity = predicted_velocity;

  // Correct with the measurement if we have one
  if (have_measurement){
    // R is sensor's uncertainty
    const float sensor_variance = sensor_noise_strength * sensor_noise_strength;
    // y = the "Surprise" error between sensor reading and our prediction
    const float error_of_surprise = sensor_measurement_cm - predicted_position;
    // S = total uncertainty our prediction uncertainty + sensor uncertainty
    const float total_error_uncertainty = predicted_position_uncertainty + sensor_variance;
    // K = kalman gain the trust factor between 0 and 1
    const float position_kalman_gain = predicted_position_uncertainty / total_error_uncertainty;
    const float velocity_kalman_gain = predicted_vel_pos_covariance / total_error_uncertainty;

    // update our uncertainty the new best guess x = xp + K*y
    corrected_position = predicted_position + position_kalman_gain * error_of_surprise; // corrected position
    corrected_velocity = predicted_velocity + velocity_kalman_gain * error_of_surprise; // corrected velocity

    // Correct our uncertainty P = (I - K*H)*Pp
    const float corrected_position_uncertainty = (1.0f - position_kalman_gain) * predicted_position_uncertainty;
    const float corrected_pos_vel_covariance = (1.0f - position_kalman_gain) * predicted_pos_vel_covariance;
    const float corrected_vel_pos_covariance = predicted_vel_pos_covariance - velocity_kalman_gain * predicted_position_uncertainty;
    const float corrected_velocity_uncertainty = predicted_velocity_uncertainty - velocity_kalman_gain * predicted_pos_vel_covariance;
    
    // rewrite the predicted uncertainty with the new and corrected uncertainty 
    predicted_position_uncertainty = corrected_position_uncertainty;
    predicted_pos_vel_covariance = corrected_pos_vel_covariance;
    predicted_vel_pos_covariance = corrected_vel_pos_covariance;
    predicted_velocity_uncertainty = corrected_velocity_uncertainty;
  }

  // save our values as the current state for the next loop
  current_position_cm = corrected_position;
  current_velocity_cms = corrected_velocity;

  position_uncertainty = predicted_position_uncertainty; 
  pos_vel_covariance = predicted_pos_vel_covariance;
  vel_pos_covariance = predicted_vel_pos_covariance;
  velocity_uncertainty = predicted_velocity_uncertainty;
}

void setup() {
  //sensor setup
  pinMode(trigPin1, OUTPUT);
  pinMode(echoPin1, INPUT);
  pinMode(trigPin2, OUTPUT);
  pinMode(echoPin2, INPUT);
  
  pinMode(button, INPUT); 
  pinMode(13, OUTPUT); // LED will light up when recording
  
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("HCSR04 + KF");
  delay(400);
  lcd.clear();

  Serial.begin(9600);
  BTSerial.begin(9600); // Bluetooth
}

void loop() {
  unsigned long start_time = micros();

  
  // fire Sensor 1
  float r1 = distanceRead(trigPin1, echoPin1);
  
  // wait to prevent crosstalk 
  delay(15); 

  // fire Sensor 2
  float r2 = distanceRead(trigPin2, echoPin2);

  unsigned long end_time = micros();

  // average logic
  float combined_measurement = NAN;
  if (!isnan(r1) && !isnan(r2)) {
    combined_measurement = (r1 + r2) / 2.0f;
  } else if (!isnan(r1)) {
    combined_measurement = r1;
  } else if (!isnan(r2)) {
    combined_measurement = r2;
  }

  // compute the real time between the two samples in seconds
  float dt = (end_time - start_time) / 1000000.0f;
  if (dt <= 0.0f){
    dt = 0.05f; 
  }

  // update the prefilter of 3 
  // feeding the averaged measurement into the prefilter
  if (!isnan(combined_measurement)) {
    prefilter_reading_oldest = prefilter_reading_middle;
    prefilter_reading_middle = prefilter_reading_newest;
    prefilter_reading_newest = combined_measurement;
  }

  // we built the measurement for kalman if we have 3 values, if not we use latest
  float final_sensor_measurement;
  bool have_measurement;
  if (!isnan(prefilter_reading_oldest) && !isnan(prefilter_reading_middle) && !isnan(prefilter_reading_newest)){
    // We have enough data for a median
    final_sensor_measurement = median3(prefilter_reading_oldest, prefilter_reading_middle, prefilter_reading_newest);
    have_measurement = true;
  }
  else if (!isnan(combined_measurement)){
    // not enough history yet, just use latest reading
    final_sensor_measurement = combined_measurement;
    have_measurement = true;
  }
  else {
    // Sensor failed to read
    final_sensor_measurement = NAN;
    have_measurement = false;
  }

  // initialize the KF filter once we have a good first measurement
  if(!kf_inited){
    if (have_measurement){
      kfInit(final_sensor_measurement);
      last_us = end_time;
    }
  }
  else {
    // Calculate how far the new measurement is from where we thought we were
    if (have_measurement && abs(final_sensor_measurement - current_position_cm) > 25.0f) {
       // glitched reading, the sensor probably lost track and found it again
       // instead of calculating a crazy speed, we reset the filter to this new spot
       kfInit(final_sensor_measurement); 
       last_us = end_time;
    } 
    else {
       // Normal update
       float kalman_delta_time = (end_time - last_us) / 1000000.0f;
       if (kalman_delta_time <= 0.0f){
         kalman_delta_time = dt; // fallback
       }
       kfUpdate(final_sensor_measurement, kalman_delta_time, have_measurement);
       last_us = end_time;
    }
  }

  lcd.setCursor(0,0);
  lcd.print("V: ");
  if (kf_inited && !isnan(current_velocity_cms)){
    char dir;
    if (current_velocity_cms > 0.5f){
      dir = '>'; // moving away from sensor
    }
    else if (current_velocity_cms < -0.5f){     
      dir = '<'; // moving towards sensor
    }
    else {
      dir = '~'; // near zero
    }
  
    lcd.print(dir);
    lcd.print(' ');
    lcd.print(current_velocity_cms, 1);
    lcd.print("cm/s ");
  }
  else {
    lcd.print("---    ");
  }

  lcd.setCursor(0,1);
  lcd.print("D:");
  if (kf_inited && !isnan(current_position_cm)){
    lcd.print(current_position_cm, 1);
    lcd.print("cm    ");
  }
  else {
    lcd.print("---   "); 
  }
  
  //data transmission from button press
  if (digitalRead(button) == HIGH){
    digitalWrite(13, HIGH); // LED On
    time = time+0.05;
    BTSerial.print(current_velocity_cms);
    BTSerial.print(",");
    BTSerial.println(time);
    }
    else {
      digitalWrite(13, LOW); // LED Off
      time = 0;
    }
  
  //Serial.println(final_sensor_measurement); // used for tuning
  delay(50);
}