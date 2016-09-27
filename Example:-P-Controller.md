The most simple controller is a simple proportional controller. In this example, a large dc motor is represented using a difference equation. The motor is driven by a PID controller configured for proportional only control. The saturation filter is disabled, which means the PID controller will output an unrealistic output. However, this is allowed in this example in order to show the effects of the proportional controller.

Supporting h files, with the exception of the PID.hpp file, has been included below in order facilitate a complete understanding of the example.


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
		Controller.SetKp (35.0f);				//Proportional gain.
		Controller.SetKi (0.0f);				//Turn integral off.
		Controller.SetKd (0.0f);				//Turn derivative off.
		Controller.SetZeroPoint (0.0f);			//Define zero.
		Controller.Initialize ();				//Initialize the controller.

		CSV_File output;						//Define output.
		output.CreateFile ("PID_Test_01.csv");	//Create output file.

		unsigned int DeltaTime = 100;			//Define constant time.
		float SV = 0;							//Define set point.
		float PV = 0;							//Define measured point.
		float PID_Out = 0;
		float Kv = 954.93f;

		//Loop through fifty test values.
		for (int i = 0; i < 50; i++) {

			std::vector<std::string> Line;
			if (i == 10) {
				//set to 3000 rpm
				SV = 3000.0f;					//Sudden change in the set point.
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

###TransferFunction.hpp
	#pragma once
	#include <vector>

	template <class DataType>
	class TransferFunction {

	public:

		TransferFunction (std::vector<DataType> Aa, std::vector<DataType> B);
		DataType Update (DataType Input, float DeltaTime);

	protected:

		std::vector<DataType> A;
		std::vector<DataType> B;

	};

	template<class DataType>
	inline TransferFunction<DataType>::TransferFunction (std::vector<DataType> A, std::vector<DataType> B) {

		this->A = A;
		this->B = B;
	}

	template<class DataType>
	inline DataType TransferFunction<DataType>::Update (DataType Input, float DeltaTime) {
	
		DataType Output = 0.25*Input + 0.5f*B[0] + 0.25f*B[1];
		Output -= -1.0f*A[0] + 0.0025f*A[1];

		B[1] = B[0];
		A[1] = A[0];
		B[0] = Input;
		A[0] = Output;

		return Output ;
	}
