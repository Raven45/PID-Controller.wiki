The next step up is to introduce both the saturation filter and the controller's anti-windup algorithm. The saturation filter will define the output limit of the controller. In the example that's been worked on in the last several examples, our motor can only be driven by a maximum of 12 volts, which means that the previous example's 100 volt response is unrealistic. In the example below, the saturation filter is enabled and set to a lower limit of 0 volts and an upper limit of 12 volts in order to simulate a real life motor. 

Anytime the output of a PI or PID controller is limited, a problem called "integrator windup" occurs. This is where the integral controller will cause the controller to greatly overshoot the set point as it begins to unwind. Below is an example of the PID-controller with the saturation filter enabled but no anti-windup enabled. The set point is 3500 rpm and the controller overshoots to 4500 rpm before beginning to unwind.

![](http://i.imgur.com/WY5nNgc.png)

The controller's anti-windup algorithm feeds back the discrepancy between the ideal output and the actual output back to the integral controller, of which a separate gain "Ks" is applied. This is used to provide varying degrees of of anti-windup. Ks is tuned to the individual application. The graph below shows the same controller as above, but with anti-windup applied and with a "Ks" gain of 0.033.

![](http://i.imgur.com/ronvVoY.png)

Only Source.cpp contains the actual example. Supporting h files are found [here.](https://github.com/Raven45/PID-Controller/wiki/Example:-P-Controller)


### Source.cpp
	#include <iostream>							//standard template library.
	#include <sstream>							//standard template library.
	#include "File.h"							//CSV file definitions.
	#include "PID.hpp"							//PID-Controller library.
	#include "TransferFunction.hpp"				//Class for implementing the plant
												//in discreet time.

	void main () {

		std::vector<float> A;
		std::vector<float> B;
		A.push_back(0.0f);						//Define initial conditions for plant
		B.push_back(0.0f);						//Define initial conditions for plant
		A.push_back (0.0f);						//Define initial conditions for plant
		B.push_back (0.0f);						//Define initial conditions for plant
		TransferFunction <float> Plant(A,B);	//Define the plant.

		ControlLib::PID<float> Controller;		//Create controller instance.
		Controller.SetKp (50.0f);				//Proportional gain.
		Controller.SetKi (0.9f);				//Small amount of integral gain.
		Controller.SetKd (0.0f);				//Turn off derivative action
		Controller.SetKs (0.024f);				//Set anti-windup gain
		Controller.SetZeroPoint (0.0f);			//Define zero.
		Controller.SetSaturationHighLimit (12.0f);
		Controller.SetSaturationLowLimit (0.0f);
		Controller.EnableSaturationFilter ();	//Turn on the saturation filter.
		Controller.Initialize ();				//Initialize the controller.

		CSV_File output;						//Define output.
		output.CreateFile ("PID_Test_01.csv");	//Create output file.

		unsigned int DeltaTime = 1;				//Define constant time.
		float SV = 0;							//Define set point.
		float PV = 0;							//Define measured point.
		float PID_Out = 0;
		float Kv = 954.93f;

		//Loop through fifty test values.
		for (int i = 0; i < 100; i++) {

			std::vector<std::string> Line;
			if (i == 10) {
				//set to 3500 rpm
				SV = 3500.0f;					//Sudden change in the set point.
			}

			//Write setpoint to file.
			Line.push_back (std::to_string (i));
			Line.push_back (std::to_string (SV));

			float Error = SV - PV; //in rpm
			float ErrorVolts = Error / Kv; //in volts

			//Call to the PID controller.
			PID_Out = Controller.Update (ErrorVolts, DeltaTime);

			//Calculate output from the plant.
			PV = 9.55f * Plant.Update (PID_Out, DeltaTime);

			//Write output to file.
			Line.push_back (std::to_string (PID_Out));
			Line.push_back (std::to_string (PV));
			output.WriteLine (Line);
		}
	}