#include <iostream>
#include <vector>
#include <matio.h>
#include <cmath>
#include <tuple>
#include <fstream>

using namespace std;

// Euler integrator for dx/dt = f(x, t)
tuple<vector<double>, vector<double>, vector<double>> euler_step(vector<double>& y, double t, double dt, vector<double>& w1, vector<double>& w2, vector<double>& w3) {
    double b0, b1, b2, b3; 
    double B1, B2, B3, B4;
    double psi, theta, phi;
    vector<double> W(3);
    vector<double> psi_vec, theta_vec, phi_vec;

    for (size_t i = 0; i < t/dt; ++i) {

        b0 = y[0];
        b1 = y[1];
        b2 = y[2];
        b3 = y[3];

        W[0] = w1[i];
        W[1] = w2[i];
        W[2] = w3[i];

        // euler to update quaternion

        B1 =  0.5*(-W[0]*b1 - W[1]*b2 - W[2]*b3);
        B2 =  0.5*(W[0]*b0 - W[1]*b3 + W[2]*b2);
        B3 =  0.5*(W[0]*b3 + W[1]*b0 - W[2]*b1);
        B4 =  0.5*(-W[0]*b2 + W[1]*b1 + W[2]*b0);

        // quaternions
        y[0] = b0 + B1*dt;
        y[1] = b1 + B2*dt;
        y[2] = b2 + B3*dt;
        y[3] = b3 + B4*dt;

        // transform quaternion to euler angles
        psi = atan2(2.0*(y[1]*y[2] + y[0]*y[3]), y[0]*y[0] + y[1]*y[1] - y[2]*y[2] - y[3]*y[3]);
        theta = asin(-2.0*(y[1]*y[3] - y[0]*y[2]));
        phi = atan2(2.0*(y[2]*y[3] + y[0]*y[1]), y[0]*y[0] - y[1]*y[1] - y[2]*y[2] + y[3]*y[3]);

        psi *= 180.0/M_PI;
        theta *= 180.0/M_PI;
        phi *= 180.0/M_PI;

        // Store angles
        psi_vec.push_back(psi);
        theta_vec.push_back(theta);
        phi_vec.push_back(phi);

    };

    return make_tuple(psi_vec, theta_vec, phi_vec);

}

int main() {
    int Nsamples = 41500;
    double dt = 0.01;
    vector<double> w1(Nsamples);
    vector<double> w2(Nsamples);
    vector<double> w3(Nsamples);
    vector<double> y(4);
    y[0] = 1.0; y[1] = 0.0; y[2] = 0.0; y[3] = 0.0;
    double psi, theta, phi;
    // Load angular velocity data from .mat file
    mat_t *matfp = Mat_Open("ArsGyro.mat", MAT_ACC_RDONLY);
    if (!matfp) {
        cerr << "Error: could not open ArsGyro.mat\n";
        return 1;
    }
    matvar_t *w1_var = Mat_VarRead(matfp, "wx");
    matvar_t *w2_var = Mat_VarRead(matfp, "wy");
    matvar_t *w3_var = Mat_VarRead(matfp, "wz");

    if (!w1_var || !w2_var || !w3_var) {
        cerr << "Error: wx, wy, or wz not found in ArsGyro.mat\n";
        Mat_Close(matfp);
        return 1;
    }

    double *w1_data = static_cast<double*>(w1_var->data);
    double *w2_data = static_cast<double*>(w2_var->data);
    double *w3_data = static_cast<double*>(w3_var->data);

    for (int i = 0; i < Nsamples; ++i) {
        w1[i] = w1_data[i];
        w2[i] = w2_data[i];
        w3[i] = w3_data[i];
    }
    Mat_VarFree(w1_var);
    Mat_VarFree(w2_var);
    Mat_VarFree(w3_var);
    Mat_Close(matfp);

    // Perform Euler integration
    vector<double> psi_vec, theta_vec, phi_vec;
    tie(psi_vec, theta_vec, phi_vec) = euler_step(y, Nsamples*dt, dt, w1, w2, w3);
    
    // Write angles to CSV file
    ofstream outfile("euler_angles.csv");
    outfile << "iteration,psi,theta,phi\n";
    for (size_t i = 0; i < psi_vec.size(); ++i) {
        outfile << i << "," << psi_vec[i] << "," << theta_vec[i] << "," << phi_vec[i] << "\n";
    }
    outfile.close();
    
    cout << "Angles saved to euler_angles.csv\n";
    cout << "Final Euler angles: psi=" << psi_vec.back() << ", theta=" << theta_vec.back() << ", phi=" << phi_vec.back() << "\n";
    cout << "Run: python3 plot_euler_angles.py\n";
    
    return 0;

}
        
