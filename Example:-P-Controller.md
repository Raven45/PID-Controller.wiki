The most simple controller is a simple proportional controller. 

    #include "PID.hpp"

    int Main() {

        ControlLib::PID <int> P_Controller;

        P_Controller.SetP(50);           //Set gain to 50
        P_Controller.SetI(0);            //Turn integral portion off
        P_Controller.SetD(0);            //Turn derivative portion off
        P_Controller.SetZeroPoint(0);    //Define zero.
        P_Controller.DisableSaturationFilter();
        
        int SetPoint = 500;

        while (1) {

            int MeasuredPoint = GetSensor();
            int Error = SetPoint - MeasuredPoint;
            int ControlSignal = P_Controller.Update(Error, DeltaTime);

            Plant.Update(ControlSignal);
        }

        return 0;
    }