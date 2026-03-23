// LIBRARIES
#include <Wire.h>
#include <SparkFun_BNO080_Arduino_Library.h>
#include <Arduino.h>
#include <TB6612_ESP32.h>
#include <PID_v1.h>
#include <TinyGPS++.h>

// DEFINITIONS
// Motor driver pin connections
#define SERIAL_SPEED  115200
#define GPS_SPEED  9600

#define PWMA 2
#define AIN1 4
#define AIN2 0
#define PWMB 27
#define BIN1 25
#define BIN2 26
#define STBY 19
#define GPSRX 17
#define GPSTX 16
#define IMUSDA 21
#define IMUSCL 22

#define SPEED_ADDITION_A 15
#define SPEED_ADDITION_B 15
#define SPEED_DEAD_ZONE 2
#define PID_SAMPLE_RATE 20

#define MAG_N_SAMPLES 6

// DUBUGGERS
//#define PLOT
#define SIMPLE_OUTPUT
//#define FINDNORTH_PLOT
//#define DEBUG

//GLOBAL VARIABLES
float euler[3];  // orientation vector calculated from quaternions experssed in radians
// these constants are used to allow you to make your motor configuration
// line up with function names like forward.  Value can be 1 or -1
const int offsetA = 1;  // PITCH
const int offsetB = -1;  // YAW
int speedMotorA = 0; // -255 to 255
int speedMotorB = 0; // -255 to 255
int refreshInterval = 20; // ms

double setpointA, inputA, outputA;  
double KpA=150.0, KiA=0.0, KdA=2.0;  //Specify the links and initial tuning parameters

double setpointB, inputB, outputB;  
double KpB=20.0, KiB=2.0, KdB=.0;  //Specify the links and initial tuning parameters

String userInput;
float yawAdjust = 110;        // to correct for orientation of north

//int disturbanceInterval = 4000; // ms
//int timeElapsed = 0;
//float targetAngle = radians(0); // radians
//float disturbanceAngle = radians(60.0);

double sunAzimuth;          // calculated angle of sun position relative to base
double sunElevation;        // calculated angle of sun position relative to base
double moonAzimuth;         // calculated angle of sun position relative to base
double moonElevation;       // calculated angle of sun position relative to base
float yCommand = 0.0;
float pCommand = 0;
uint32_t sunriseTime;
uint32_t sunsetTime;
uint8_t secCheck;
float yawPrev = 0.0;
bool engagePID = 0;
int loopCt = 0;

// OBJECTS
TinyGPSPlus gps;
BNO080 myIMU;
PID pidA(&inputA, &outputA, &setpointA, KpA, KiA, KdA, DIRECT);
PID pidB(&inputB, &outputB, &setpointB, KpB, KiB, KdB, DIRECT);
Motor motorA = Motor(AIN1, AIN2, PWMA, offsetA, STBY,5000 ,8,1 ); // PITCH
Motor motorB = Motor(BIN1, BIN2, PWMB, offsetB, STBY,5000 ,8,2 ); // YAW


void setup()
{
  // begin serial Communication
  Serial.begin(SERIAL_SPEED);  // for debugging communication
  Serial2.begin(GPS_SPEED);    // for GPS communication; uses second serial port on ESP32

  Wire.begin();

  if (myIMU.begin() == false)
  {
    Serial.println("BNO080 not detected at default I2C address. Check your jumpers and the hookup guide. Freezing...");
    while (1);
  }

  Wire.setClock(400000); //Increase I2C data rate to 400kHz

  myIMU.enableRotationVector(50); //Send data update every 50ms
  myIMU.enableMagnetometer(50); //Send data update every 50ms

  // set target angle as PID setpointA
  setpointA = 0;  // radians as it is being compared to euler[x]
  setpointB = 0;  // radians as it is being compared to euler[x]
  
  //turn the PID on
  pidA.SetMode(AUTOMATIC);
  pidA.SetOutputLimits(-128,127);
  pidA.SetSampleTime(PID_SAMPLE_RATE);
  
  pidB.SetMode(AUTOMATIC);
  pidB.SetOutputLimits(-128,127);
  pidB.SetSampleTime(PID_SAMPLE_RATE);

  // rotate for a while to see if mag values change
  findNorth();
}

void loop()
{ 
  // if GPS data is available, read and recalculate sun position
  getGPSData();

  // set sun elevation as motor A setpointA; convert to Radians
  setpointA = radians(sunElevation);
  setpointB = 0.0;

  // check for updated yawAdjust from serial input
  if(Serial.available()){
      userInput = Serial.readStringUntil('\n');
      yawAdjust = userInput.toFloat();
      if (yawAdjust > 180.0) {yawAdjust = 180.0;}
      if (yawAdjust < -180.0) {yawAdjust = -180.0;}
      Serial.print("yawAdjust updated: ");
      Serial.println(yawAdjust);
  }
  
  //Look for reports from the IMU
  if (myIMU.dataAvailable() == true) {
    float quatI = myIMU.getQuatI();
    float quatJ = myIMU.getQuatJ();
    float quatK = myIMU.getQuatK();
    float quatReal = myIMU.getQuatReal();
    float quatRadianAccuracy = myIMU.getQuatRadianAccuracy();

    // convert to euler angles for intuitive readout 
    // RADIANS
    euler[0] = atan2(2.0f * (quatJ * quatK + quatI * quatReal), quatI * quatI + quatJ * quatJ - quatK * quatK - quatReal * quatReal);
    euler[1] = -asin(2.0f * (quatJ * quatReal - quatI * quatK));
    euler[2] = atan2(2.0f * (quatI * quatJ + quatK * quatReal), quatI * quatI - quatJ * quatJ - quatK * quatK + quatReal * quatReal);

    // invert euler[2]
    euler[2] = euler[2] * -1;

    // add yawAdjust to euler[2] and correct range
    // ensure that euler[2] remains between -pi and pi
//    Serial.print(degrees(euler[2])); Serial.print(" -> ");
    euler[2] += radians(yawAdjust);
//    euler[2] += 2*PI; // ensures that euler[2] is not negative before fmod
    euler[2] = fmod(euler[2],2*PI);
//    euler[2] -= PI; // returns range to -pi to pi
//    Serial.print(degrees(euler[2])); Serial.print("\t");

    // use the difference between target angle (sunAzimuth) and current angle (euler[2]) to resolve YAW
    float yawDiff = radians(sunAzimuth) - euler[2];
    // adjust if difference exceeds 180
    if (yawDiff > radians(180.0)) {
      euler[2] += radians(360.0);
    }
    if (yawDiff < radians(-180.0)) {
      euler[2] -= radians(360.0);
    }
    // recalculate yawDiff
    yawDiff = radians(sunAzimuth) - euler[2];

    // A corresponds to PITCH
    inputA = euler[1];  // recall that euler[x] is in radians
    pidA.Compute();
    speedMotorA = round(outputA);

    // B corresponds to YAW
    inputB = yawDiff;  // recall that euler[x] is in radians
    pidB.Compute();
    speedMotorB = round(outputB);
    
    // motor appears only to run with about speed inputA of 15 or higher (or -15 or lower)
    //   add/subtract 15 to cut out this dead zone (-15 < speedMotorA < 15)
    if (abs(speedMotorA) < SPEED_DEAD_ZONE) {
      speedMotorA = 0;
    } else if (speedMotorA > 0) {
      speedMotorA += SPEED_ADDITION_A;
    } else if (speedMotorA < 0) {
      speedMotorA -= SPEED_ADDITION_A;
    }

    // motor appears only to run with about speed inputA of 15 or higher (or -15 or lower)
    //   add/subtract 15 to cut out this dead zone (-15 < speedMotorA < 15)
    if (abs(speedMotorB) < SPEED_DEAD_ZONE) {
      speedMotorB = 0;
    } else if (speedMotorB > 0) {
      speedMotorB += SPEED_ADDITION_B;
    } else if (speedMotorB < 0) {
      speedMotorB -= SPEED_ADDITION_B;
    }

    // comment out these lines to disable a motor
    motorA.drive(speedMotorA);
    motorB.drive(speedMotorB);
    

    #ifndef PLOT
//      Serial.print("setpointA: ");
//      Serial.print(degrees(setpointA));
//      Serial.print("\tsetpointB: ");
//      Serial.print(degrees(setpointB));
//      Serial.print("\teuler[0],[1],[2] - \t");
//      Serial.print(degrees(euler[0]));
//      Serial.print("\t");
//      Serial.print(degrees(euler[1]));
//      Serial.print("\t");
//      Serial.print(degrees(euler[2]));
//      Serial.print("\tspeedMotorA: ");
//      Serial.print(speedMotorA);
//      Serial.print("\tspeedMotorB: ");
//      Serial.print(speedMotorB);
//      Serial.println();

      Serial.print("sunEl: "); Serial.print(sunElevation); Serial.print(" ("); Serial.print(degrees(euler[1])); Serial.print(")\t");
      Serial.print("sunAz: "); Serial.print(sunAzimuth); Serial.print(" ("); Serial.print(degrees(euler[2])); Serial.print(")\t");
      Serial.print("speedA,B: "); Serial.print(speedMotorA);  Serial.print(","); Serial.print(speedMotorB);
      Serial.print("\t ");
      Serial.println(yawAdjust);
    #endif

    #ifdef PLOT
      Serial.print(degrees(setpointA));
      Serial.print(",");
      Serial.print(degrees(euler[1]));
//      Serial.print(",");
//      Serial.print(speedMotorA);
      Serial.println();
    #endif
    
  }
}



//void runMotorsIMU (float targetA, float inA, float targetB, float inB)


void sunPosition(int currentYear, int currentMonth, int currentDay, int currentHour, int currentMinute, int currentSecond, double currentLatitude, double currentLongitude) {
  // takes in current date (ints for year, month, day), current time (ints for hours, minutes, seconds),
  //   and current global coordinates. Modifies global variables to reflect updated calculations.
  //   Returns nothing.
  // see https://www.esrl.noaa.gov/gmd/grad/solcalc/calcdetails.html
  // see http://www.stjarnhimlen.se/comp/tutorial.html for method

  // check time elapsed
  #ifdef DEBUG
      int timeElapsed = millis();
  #endif     

  // display basic info for debugging
  #ifdef DEBUG
      // Latitude in degrees (double)
      Serial.println();
      Serial.print("GPS Latitude, Longitude: ("); 
      Serial.print(currentLatitude, 6);      
      // Longitude in degrees (double)
      Serial.print(", "); 
      Serial.print(currentLongitude, 6); 
      Serial.println(")");
      
      // display current time in legible form
      Serial.print("Current date and time: ");
      Serial.print(currentDay);
      Serial.print("/");  
      Serial.print(currentMonth);
      Serial.print("/");
      Serial.print(currentYear);
      Serial.print("  ");
      Serial.print(currentHour);
      Serial.print(":");  
      Serial.print(currentMinute);
      Serial.print(":");
      Serial.println(currentSecond);
  #endif 

  #ifdef SIMPLE_OUTPUT
      // display current time in legible form
      Serial.print(currentDay);
      Serial.print("/");  
      Serial.print(currentMonth);
      Serial.print("/");
      Serial.print(currentYear);
      Serial.print("  ");
      Serial.print(currentHour);
      Serial.print(":");  
      Serial.print(currentMinute);
      Serial.print(":");
      Serial.print(currentSecond);
  #endif
  
  // Calculate current julian day, jd, from Astronomical Algorithms method
  //   valid for positive and negative years in Gregorian calendar, but no negative jd
  // if M = 1 or 2 (ie, Jan or Feb), let Y = Y-1 and M = M+12;
  //   in other words, consider it the 13th or 14th month of the previous year

  if (currentMonth == 1 || currentMonth == 2) {
    currentMonth += 12;
    currentYear -= 1;
  }
  
  int a = floor(currentYear/100);
  int b = 2 - a + floor(a/4);
  double jd = floor(365.25 * (currentYear + 4716)) + floor(30.6001 * (currentMonth+1)) + currentDay + b - 1524.5;

  // add contribrution to jd from time
  double currentTime = (currentHour*3600ul + currentMinute*60 + currentSecond)/86400.0;
  jd += currentTime;

  // convert to Julian Century (36525 days) completed as floating point between 0 and 1
  //  I forget what 2451545 is exactly - brings the dates within a contemporary range or something
  double jc = (jd-2451545)/36525.0;

  // calculate geometric mean solar longitude in degrees, subtracting full rotations
  double SunLong = 280.46646 + jc*(36000.76983 + jc*0.0003032);
  SunLong = (SunLong/360.0 - floor(SunLong/360.0)) * 360.0;  // mod 360
  
  // calculate geometric mean anomoly of the sun
  double SunAnom = 357.52911+jc*(35999.05029-0.0001537*jc);
  SunAnom = (SunAnom/360.0 - floor(SunAnom/360.0)) * 360.0;  // mod 360

  // calculate eccentricity of earth orbit
  double EarthEcc = 0.016708634-jc*(0.000042037+0.0000001267*jc);

  // equation of the center between sun and earth
  double EqCen = sin(PI/180.0*(SunAnom))*(1.914602-jc*(0.004817+0.000014*jc))+sin(PI/180.0*(2*SunAnom))*(0.019993-0.000101*jc)+sin(PI/180.0*(3*SunAnom))*0.000289;

  // calculate current true sun longitude
  double TrueSunLong = EqCen + SunLong;

  // calculate current true sun anomoly (degrees)
  double TrueSunAnom = SunAnom + EqCen;

  // calculate sun apparent longitude (degrees)
  double SunAppLong = TrueSunLong-0.00569-0.00478*sin(PI/180.0*(125.04-1934.136*jc));

  // calculate mean oblique ecliptic (degrees)
  double OblEcl = 23+(26+((21.448-jc*(46.815+jc*(0.00059-jc*0.001813))))/60)/60;

  // calculate oblique correction (degrees)
  double OblCorr = OblEcl+0.00256*cos(PI/180.0*(125.04-1934.136*jc));

  // calculate sun declination (degrees)
  double SunDecl = 180.0/PI*(asin(sin(PI/180.0*(OblCorr))*sin(PI/180.0*(SunAppLong))));

  // culculate current 'var y' as used in NOAA sheet, apparently units radians
  double VarY = tan(PI/180.0*(OblCorr/2))*tan(PI/180.0*(OblCorr/2));

  // calculate current equation of time (minutes)
  double EqTime = 4*180.0/PI*(VarY*sin(2*PI/180.0*(SunLong))-2*EarthEcc*sin(PI/180.0*(SunAnom))+4*EarthEcc*VarY*sin(PI/180.0*(SunAnom))*cos(2*PI/180.0*(SunLong))-0.5*VarY*VarY*sin(4*PI/180.0*(SunLong))-1.25*EarthEcc*EarthEcc*sin(2*PI/180.0*(SunAnom)));

  // calculate current sunrise hour angle (degrees)
  double HASunrise = 180.0/PI*(acos(cos(PI/180.0*(90.833))/(cos(PI/180.0*(gps.location.lat()))*cos(PI/180.0*(SunDecl)))-tan(PI/180.0*(gps.location.lat()))*tan(PI/180.0*(SunDecl))));
  
  // calculate current solar noon LST as a number between 0 (start of day local midnight) and 1 (24 hours later)
  double NoonLST = (720-4*gps.location.lng()-EqTime)/1440;

  // calculate current Sunrise time LST as a number between 0 (start of day local midnight) and 1 (24 hours later)
  //   note that this value must be declared in the main sketch and modified here
  double SunriseLST = NoonLST-HASunrise*4/1440;
  sunriseTime = SunriseLST*86400;  // modify global variable

  // calculate current sunset time LST as a number between 0 (start of day local midnight) and 1 (24 hours later)
  //   note that this value must be declared in the main sketch and modified here
  double SunsetLST = NoonLST+HASunrise*4/1440;
  sunsetTime = SunsetLST*86400;   // modify global variable

  // calculate daily sunlight duration
  double SunDur = 8*HASunrise;

  // calculate true solar time in minutes; multiplication by zero at end for time zone accounting, not used here
  double TrueSunTime = fmod(currentTime*1440.0+EqTime+4*currentLongitude-60*0, 1440.0);

  // calculate hour angle in degrees according to the true sun time above
  //   calcualted differently dpending on time
  double HA;
  if (TrueSunTime/4.0 < 0) {
    HA = TrueSunTime/4.0 + 180.0;
  } else {
    HA = TrueSunTime/4.0 - 180.0;
  }

  // calcualte solar zenith angle
  double SunZen = 180.0/PI*(acos(sin((currentLatitude)*PI/180.0)*sin((SunDecl)*PI/180.0)+cos((currentLatitude)*PI/180.0)*cos((SunDecl)*PI/180.0)*cos((HA)*PI/180.0)));

  // calculate solar elevation Angle; update global variable
  sunElevation = 90.0 - SunZen;

  // Calculate the atmospheric refraction; this is calculated different depending on the height of sun in the sky
  //  this may be completely unnecessary given the accuracy of the whole system
  //  AND IN FACT this device (sun compass) is intended to point where the sun actually is - therefore we want to ignore refraction
  // ALSO IT DOESn't WORK RIGHT - spazzes out during the day, ie when sun between 5 and 85 degrees
  double AtmoRefr = 0;
//  if (round(sunElevation) > 85) {
//    AtmoRefr = 0;
//  } else if (round(sunElevation) > 5) {
//    AtmoRefr = 58.1d/tan((sunElevation)*PI/180.0) - 0.07d/pow(tan((sunElevation)*PI/180.0),3) + 0.000086d / pow(tan((sunElevation)*PI/180.0),5) / 3600.0;
//  } else if (round(sunElevation*1000.0) > -575) {
//    1735.0d+sunElevation * (-518.2d+sunElevation*(103.4+sunElevation*(-12.79+sunElevation*0.711))),-20.772/tan((sunElevation)*PI/180.0) / 3600.0;
//  } else {
//    AtmoRefr = 0;
//  }

  // correct sunElevatione for effect of atmospheric refraction on apparent position; update global variable
//  sunElevation += AtmoRefr;

  // Calculate Sun Azimuth angle
//  if (round(HA*1000.0) > 0) {
//    sunAzimuth = fmod(180.0/PI*(acos(((sin(PI/180.0*(currentLatitude))*cos(PI/180.0*(SunZen)))-sin(PI/180.0*(SunDecl)))/(cos(PI/180.0*(currentLatitude))*sin(PI/180.0*(SunZen)))))+180,360.0);
//  } else {
//    sunAzimuth = fmod(540-180.0/PI*(acos(((sin(PI/180.0*(currentLatitude))*cos(PI/180.0*(SunZen)))-sin(PI/180.0*(SunDecl)))/(cos(PI/180.0*(currentLatitude))*sin(PI/180.0*(SunZen))))),360.0);
//  }
  if (round(HA*1000.0) > 0) {
    sunAzimuth = fmod(degrees(acos(((sin(radians(currentLatitude))*cos(radians(SunZen)))-sin(radians(SunDecl)))/(cos(radians(currentLatitude))*sin(radians(SunZen)))))+180,360.0);
  } else {
    sunAzimuth = fmod(540-180.0/PI*(acos(((sin(radians(currentLatitude))*cos(radians(SunZen)))-sin(radians(SunDecl)))/(cos(radians(currentLatitude))*sin(radians(SunZen))))),360.0);
  }

  //set sunAzimuth range to -180 to 180 degrees
//  sunAzimuth -= radians(180.0);

  secCheck = currentSecond;
  
  #ifdef DEBUG    
    Serial.print("Julian Day              \t");
    Serial.println(jd,6);
    Serial.print("Julian Century          \t");
    Serial.println(jc,6);
    Serial.print("Geom Mean Long Sun (deg)\t");
    Serial.println(SunLong,6);
    Serial.print("Geom Mean Anom Sun (deg)\t");
    Serial.println(SunAnom,6);
    Serial.print("Eccent Earth Orbit      \t");
    Serial.println(EarthEcc,6);
    Serial.print("Sun Eq of Ctr           \t");
    Serial.println(EqCen,6);
    Serial.print("Sun True Long (deg)     \t");
    Serial.println(TrueSunLong,6);
    Serial.print("Sun True Anom (deg)     \t");
    Serial.println(TrueSunAnom,6);
    Serial.print("Sun App Long (deg)      \t");
    Serial.println(SunAppLong,6);
    Serial.print("Mean Obliq Ecliptic (deg)\t");
    Serial.println(OblEcl,6);
    Serial.print("Obliq Corr (deg)        \t");
    Serial.println(OblCorr,6);
    Serial.print("Sun Rt Ascen (deg)      \t");
    Serial.println();
    Serial.print("Sun Declin (deg)        \t");
    Serial.println(SunDecl,6);
    Serial.print("var y                   \t");
    Serial.println(VarY,6);
    Serial.print("Eq of Time (minutes)    \t");
    Serial.println(EqTime,6);
    Serial.print("HA Sunrise (deg)        \t");
    Serial.println(HASunrise,6);
    Serial.print("Solar Noon (LST)        \t");
    Serial.println(NoonLST,6);
    Serial.print("Sunlight Duration (minutes)\t");
    Serial.println(SunDur,6);
    Serial.print("True Solar Time (min)   \t");
    Serial.println(TrueSunTime,6);
    Serial.print("Hour Angle (deg)        \t");
    Serial.println(HA,6);
    Serial.print("Solar Zenith Angle (deg)\t");
    Serial.println(SunZen,6);
    Serial.print("Solar Elevation Angle (deg)\t");
    Serial.println(sunElevation,6);
    Serial.print("Approx Atmospheric Refraction (deg)\t");
    Serial.println(AtmoRefr,6);
    Serial.print("Solar Elevation corrected for atm refraction (deg)\t");
    Serial.println(sunElevation);
    Serial.print("Solar Azimuth Angle (deg cw from N)               \t");    
    Serial.println(sunAzimuth);

//    Serial.print("SunRISE time:           \t");
//    Serial.print(sunriseTime/3600);  // hours: integer math drops remainder
//    Serial.print(":");
//    Serial.print(((sunriseTime - (sunriseTime%60)) /60) %  60);  // minutes
//    Serial.print(":");
//    Serial.println(sunriseTime % 60); // seconds
//  
//    Serial.print("SunSET time:            \t");
//    Serial.print(sunsetTime/3600);  // hours: integer math drops remainder
//    Serial.print(":");
//    Serial.print(((sunsetTime - (sunsetTime%60)) /60) %  60);  // minutes
//    Serial.print(":");
//    Serial.println(sunsetTime % 60); // seconds
  #endif

  #ifdef PLOT_DEBUG
      Serial.print(sunElevation);
      Serial.print(" ");
      Serial.print(sunAzimuth);
      Serial.println(" ");
  #endif

  #ifdef SIMPLE_OUTPUT
      Serial.print("\t(");
      Serial.print(currentLatitude,6);
      Serial.print(", ");
      Serial.print(currentLongitude,6);
      Serial.print(")\tAz: ");
      Serial.print(sunAzimuth);
      Serial.print("° El: ");
      Serial.print(sunElevation);
      Serial.println("°");
  #endif
  
  #ifdef DEBUG
      timeElapsed = millis() - timeElapsed;
      Serial.print("Recalculation and printout time (ms): ");
      Serial.println(timeElapsed);
  #endif

} // end sunPosition



void findNorth ()
{ 
  #ifndef FINDNORTH_PLOT
      Serial.print("Finding north...");
  #endif
  #ifdef FINDNORTH_PLOT
      Serial.print("X");
      Serial.print(F(" "));
      Serial.print("Y");
      Serial.print(F(" "));
      Serial.print("yMagAvg");
      Serial.print(F(" "));
      Serial.print("Z");
      Serial.print(F(" "));
      Serial.print(degrees(euler[2]));
      Serial.print(" ");
  #endif
  
  bool done = false;
  float yawTarget = 0.0;

  // set up rolling average for mag measurement
  float yMagPrev[MAG_N_SAMPLES];
  memset(yMagPrev,0,MAG_N_SAMPLES);
  int yMagCt = 0;
  float yMagAvg = 0.0;
  float yMagAvgPrev = 0.0;
  int dir = 1;
  
  // function rotates through some number of rotations,
  //   records where maximum mag values occur corresponding to some known direction
  while (!done) {
//    motorB.drive(60);

    //Look for reports from the IMU
    if (myIMU.dataAvailable() == true) {
      float quatI = myIMU.getQuatI();
      float quatJ = myIMU.getQuatJ();
      float quatK = myIMU.getQuatK();
      float quatReal = myIMU.getQuatReal();
      float quatRadianAccuracy = myIMU.getQuatRadianAccuracy();
  
      // convert to euler angles for intuitive readout 
      // RADIANS
      euler[0] = atan2(2.0f * (quatJ * quatK + quatI * quatReal), quatI * quatI + quatJ * quatJ - quatK * quatK - quatReal * quatReal);
      euler[1] = -asin(2.0f * (quatJ * quatReal - quatI * quatK));
      euler[2] = atan2(2.0f * (quatI * quatJ + quatK * quatReal), quatI * quatI - quatJ * quatJ - quatK * quatK + quatReal * quatReal);

      // increment yawTarget
      yawTarget += dir * 0.8;  // actual speed depends on how fast this runs. not ideal, whatever
      if (yawTarget > 360.0) {
        yawTarget -= 360.0;
      }
      if (yawTarget < 0.0) {
        yawTarget += 360.0;
      }
  //    Serial.println(yawTarget);

      // use the difference between target angle (sunAzimuth) and current angle (euler[2]) to resolve YAW
      float yawDiff =  radians(yawTarget) - euler[2];
      // adjust if difference exceeds 180
      if (yawDiff > radians(180.0)) {
        euler[2] += radians(360.0);
      }
      if (yawDiff < radians(-180.0)) {
        euler[2] -= radians(360.0);
      }
      // recalculate yawDiff
      yawDiff = radians(yawTarget) - euler[2]; 
  
      // set PID targets; 
      // both zero as we want pitch (setpointA) to be horizontal 
      //   and yaw (setpointB) to follow yawTarget
      setpointA = 0.0;
      setpointB = 0.0;    
  
      // A corresponds to PITCH
      inputA = euler[1];  // recall that euler[x] is in radians
      pidA.Compute();
      speedMotorA = round(outputA);
  
      // B corresponds to YAW
      inputB = yawDiff;  // recall that euler[x] is in radians
      pidB.Compute();
      // I DON'T KNOW WHY this needs to be inverted to run in the right direction
      speedMotorB = -round(outputB);
      
      // motor appears only to run with about speed inputA of 15 or higher (or -15 or lower)
      //   add/subtract 15 to cut out this dead zone (-15 < speedMotorA < 15)
      if (abs(speedMotorA) < SPEED_DEAD_ZONE) {
        speedMotorA = 0;
      } else if (speedMotorA > 0) {
        speedMotorA += SPEED_ADDITION_A;
      } else if (speedMotorA < 0) {
        speedMotorA -= SPEED_ADDITION_A;
      }

      if (abs(speedMotorB) < SPEED_DEAD_ZONE) {
        speedMotorB = 0;
      } else if (speedMotorB > 0) {
        speedMotorB += SPEED_ADDITION_B;
      } else if (speedMotorB < 0) {
        speedMotorB -= SPEED_ADDITION_B;
      }
  
      // comment out these lines to disable a motor
      motorA.drive(speedMotorA);
      motorB.drive(speedMotorB);
      
      float x = myIMU.getMagX();
      float y = myIMU.getMagY();
      float z = myIMU.getMagZ();
      byte accuracy = myIMU.getMagAccuracy();

      // find rolling average of Y
      yMagAvgPrev = yMagAvg; // store previous value
      yMagAvg = 0; // reset value for new calculation
      yMagPrev[yMagCt] = y;
      
      for (auto i=0; i<MAG_N_SAMPLES; i++) {
        yMagAvg += yMagPrev[i];
      }
      
      yMagAvg = yMagAvg / MAG_N_SAMPLES;

      yMagCt++;
      if (yMagCt >= MAG_N_SAMPLES) {
        yMagCt = 0;
      }
      
      // FROM THE PLOT, at Y's max value, the pointer is East, 270deg
      //   in other words, when X is positive and Y is 0, we're pointing north
      // so: check if x is positive, yMagAvgPrev is negative, and yMagAvg is positive
      //    checking that x is positive is probably redundant
      if (yMagAvgPrev<0 && yMagAvg>0) {
        Serial.print("\nThat's north! Here euler[2] reads: ");
        Serial.println(degrees(euler[2]));
        Serial.println();

        // save this as yawAdjust; may need a +/- pi or pi/2
        yawAdjust = degrees(euler[2]);

        // drive forward a little, then reverse direction to double check
        motorB.drive(40,1000);
        dir = -1;
//        done = true;
      }

      // check if reverse has found north
      if (dir == -1 && yMagAvgPrev>0 && yMagAvg<0) {
        Serial.print("\nAnd that's it from the other direction! Here euler[2] reads: ");
        Serial.println(degrees(euler[2]));
        Serial.println();

        // take the average of the two values
        yawAdjust = (yawAdjust + degrees(euler[2])) / 2;

        done = true;
      }

      #ifndef FINDNORTH_PLOT
          Serial.print(x, 2);
          Serial.print(F(", "));
          Serial.print(y, 2);
          Serial.print(F(", "));
          Serial.print(z, 2);
          Serial.print(F(", "));
          printAccuracyLevel(accuracy);
          Serial.print(F("\t"));
          Serial.print(degrees(euler[1]));
          Serial.print(F(", "));
          Serial.print(degrees(euler[2]));
          Serial.print(F(" ("));
          Serial.print((yawTarget));
          Serial.print(F(", "));
          Serial.print(degrees(yawDiff));
          Serial.print(F("), "));
          Serial.print(speedMotorA);
          Serial.print(F(", "));
          Serial.print(speedMotorB);
      #endif

      #ifdef FINDNORTH_PLOT
          // FROM THE PLOT, at Y's max value, the pointer is East, 270deg
          //   in other words, when X is positive and Y is 0, we're pointing north
          Serial.print(x, 2);
          Serial.print(F(" "));
          Serial.print(y, 2);
          Serial.print(F(" "));
          Serial.print(yMagAvg, 2);
          Serial.print(F(" "));
          Serial.print(z, 2);
          Serial.print(F(" "));
          Serial.print(degrees(euler[2]));
          Serial.print(" ");
      #endif
  
      Serial.println();
    }
  }
  
  Serial.println(" Done.");
  
} // end FindNorth


void getGPSData () 
{
  // if GPS data is available, read and recalculate sun position
  while (Serial2.available() > 0){
    gps.encode(Serial2.read());
    // calculation seems to run twice per second if only gps.location.isUpdated() is checked
    //   second logic terms checks to see if the value of the second has actually changed since the previous calculation
    if (gps.location.isUpdated() && secCheck != gps.time.second()){      
      sunPosition(gps.date.year(),gps.date.month(),gps.date.day(),gps.time.hour(),gps.time.minute(),gps.time.second(),gps.location.lat(),gps.location.lng());
    }
    // enable PID if GPS is reading
    if (gps.location.isValid() && engagePID == 0 && loopCt > 10) {
      engagePID = 1;
      Serial.println("\n\nPID automatically engaged\n");
    }
  } // end GPS encode tight loop
}


//Given a accuracy number, print what it means
void printAccuracyLevel(byte accuracyNumber)
{
  if(accuracyNumber == 0) Serial.print(F("Unreliable"));
  else if(accuracyNumber == 1) Serial.print(F("Low"));
  else if(accuracyNumber == 2) Serial.print(F("Medium"));
  else if(accuracyNumber == 3) Serial.print(F("High"));
}
