#include <Arduino.h>
#include <PID.h>

//PID Parameters, set once bevore the start of a run
float pidP;   //Well, the obvious Controller Parameters
float pidI;
float pidD;

int integrationDepth = 100;
int derivateFloatingAverageDepth = 5;
const int E_pressureIntegersArrayLength = 300;
const int E_pressureDerivateArrayLength = 10;

//PID Running Variables, all pressures in kPa, all time in microsecond
float E_pressureCurrent; 
float E_pressurePrevious;
float E_pressureIntegral;
float E_pressureDerivate;
float E_pressureIntegersArray[E_pressureIntegersArrayLength]; //"Circular" Array for past errors
float E_pressureDerivateArray[E_pressureDerivateArrayLength];
int arrayIntegrationCurrentPosition;
int arrayDerivateCurrentPosition;
int targetDepth; //in cm
unsigned long currentTime = 0;
unsigned long previousTime = 0;
unsigned long timeDif;


//Calculates controlled StepperPosition relative to NBP, intendet for call each tick, based on errors in pressure
int PIDeachStep(float currentPressure){
    //1) Calculate current Error
    E_pressurePrevious = E_pressureCurrent;
    E_pressureCurrent = targetDepth / 10.0 - currentPressure; //Formula I think, check later

    //2) Calculate Time difference to previous loop
    previousTime = currentTime;
    currentTime = micros();
    timeDif = currentTime - previousTime;

    //3) Add timeweighted Errors to array
    E_pressureIntegersArray[arrayIntegrationCurrentPosition % E_pressureIntegersArrayLength] = E_pressureCurrent * timeDif * 1e-6;
    float derivateError = (E_pressureCurrent - E_pressurePrevious) / (timeDif * 1e-6); //Decrease to kPa/s
    E_pressureDerivateArray[arrayDerivateCurrentPosition % E_pressureDerivateArrayLength] = derivateError;

    //4) Calculate Integer Error
    E_pressureIntegral = 0;
    for(int i = arrayIntegrationCurrentPosition; i > arrayIntegrationCurrentPosition - integrationDepth; i--){
        E_pressureIntegral += E_pressureIntegersArray[(i + E_pressureIntegersArrayLength) % E_pressureIntegersArrayLength];
    }

    //5) Calculate floating average Derivate
    E_pressureDerivate = 0;
    for(int i = arrayDerivateCurrentPosition; i > arrayDerivateCurrentPosition - derivateFloatingAverageDepth; i--){
        E_pressureDerivate += E_pressureDerivateArray[(i + E_pressureDerivateArrayLength) % E_pressureDerivateArrayLength];
    }
    E_pressureDerivate = E_pressureDerivate / derivateFloatingAverageDepth;

    //6) Increment current array position
    arrayIntegrationCurrentPosition = (arrayIntegrationCurrentPosition ++) % E_pressureIntegersArrayLength;
    arrayDerivateCurrentPosition = (arrayDerivateCurrentPosition ++) % E_pressureDerivateArrayLength;

    //7) Calculate and return controller value
    return pidP * E_pressureCurrent + pidI * E_pressureIntegral + pidD * E_pressureDerivate;
}