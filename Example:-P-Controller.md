The most simple controller is a simple proportional controller. In this example, a 955 Kv, brushed direct current motor with a significant amount of intertia is represented using a difference equation. The motor is driven by a PID controller configured for proportional only control. The saturation filter is disabled, which means the PID controller will output an unrealistic output. However, this is allowed in this example in order to show the effects of the proportional controller.

The motor in this example is driven to a set point of 3,000 rpm. The PID controller is a voltage device, meaning that it takes an error in volts and calculates a control signal in volts. The error has to be converted from rpms to volts before being fed to the PID controller. The resulting output of the sample code listed below is shown here:

![](http://i.imgur.com/sTCWpE4.png)

Only Source.cpp contains the actual example. Supporting h files, with the exception of the PID.hpp file, has been included below in order facilitate a complete understanding of the example.

The controller is defined by the line "ControlLib::PID<float> Controller;." Here the class name is "PID" and the namespace is "ControlLib (ControlLib may see future expansions)." "PID" is a template class, which means that the data type used for both inputs and outputs can be customized to anything you wish. In this example, we use a float (floats not recommended on embedded systems not equipped with an FPU). the CARE-Drone project, of which this controller is derived from, used a four dimensional vector called a quaternion as the data type. 

If you use a custom class, then it's required that the comparison operators be defined within that class, as the PID controller class relies on these operators.

It is not required that you define the gains, but it is recommended. The gains have default values: 1 for Kp and 0 for all other gains.

It is required that the SetZeroPoint function be called before calling the Initialize function. Let me repeat, **you must call SetZeroPoint before calling Initialize!** Not doing this will result in unexpected and undefined behavior. The reason why this function exists is so that users can define what zero is for custom classes. For example, in the CARE-Drone project, the data type being used as the input/output signals was a quaternion (custom C++ class), and the zero point was defined as "[1, 0, 0, 0]."

In addition, the controller must be initialized before being used. This is done by calling Initialize.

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
		Controller.SetZeroPoint (0.0f);			//Define zero. This is required.
		Controller.Initialize ();				//Initialize the controller. This is required.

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

###File.h
	#pragma once
	#include <fstream>
	#include <string>
	#include <vector>

	class CSV_File {

	public:
		CSV_File ();
		~CSV_File ();

		void CreateFile (std::string FilePath);
		void OpenFile (std::string FilePath);
		void CloseFile ();

		void WriteLine (std::vector<std::string> Cells);

	private:
		std::fstream FileStream;
		std::string FilePath;
		bool FileIsOpen;

		std::string * Columns;
		std::string * Rows;
	};

###File.cpp
	#include "File.h"

	CSV_File::CSV_File () {
		this->FilePath = "default.csv";
		this->FileIsOpen = false;
	}

	CSV_File::~CSV_File () {

		if (FileIsOpen) {
			CloseFile ();
		}
	}

	void CSV_File::CreateFile (std::string FilePath) {

		//Set file path.
		this->FilePath = FilePath;

		//Append .csv extension if not present.
		if (FilePath.substr (FilePath.size () - 4) != ".csv") {
			this->FilePath.append (".csv");
		}

		//Clear the file stream buffer.
		FileStream.clear ();

		//Force the OS to create the file in the file system.
		FileStream.open (FilePath.c_str (), std::ios::out);

		//Close the file.
		FileStream.close ();

		//Reopen the file with the needed options.
		FileStream.open (FilePath.c_str (), std::ios::in | std::ios::out);

		//Mark the internal flag that we have an open file.
		this->FileIsOpen = true;
	}

	void CSV_File::OpenFile (std::string FilePath) {

		if (FilePath.substr (FilePath.size () - 4) == ".csv") {
		
			this->FilePath = FilePath;

			//Clear the file stream buffer.
			FileStream.clear ();

			//Attempt to open the file
			FileStream.open (FilePath.c_str (), std::ios::in);

			if (FileStream) {

				//Close the file.
				FileStream.close ();

				//Re-open file with proper flags
				FileStream.open (FilePath.c_str (), std::ios::in | std::ios::out | std::ios::app);
			}

			//File doesn't exist
			else {
				this->FileIsOpen = false;
			}
		}
	}

	void CSV_File::CloseFile () {

		this->FileIsOpen = false;

		FileStream.flush ();
		FileStream.close ();
	}

	void CSV_File::WriteLine (std::vector<std::string> Cells) {

		std::string Line = "";

		Line.append (Cells[0]);
		for (int i = 1; i < Cells.size (); i++) {
			Line.append (",");
			Line.append (Cells[i]);
		}

		//Write our line.
		FileStream.write (Line.c_str (), Line.size ());
		FileStream.write ("\n", 1);
	}
