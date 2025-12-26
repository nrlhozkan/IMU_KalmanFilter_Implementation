#include <iostream>
#include <vector>
#include <matio.h>
#include <cmath>
#include <tuple>
#include <fstream>
#include <Eigen/Dense>

using namespace std;
using namespace Eigen;

// Global flags
bool normalization = true;

vector<double> euler_to_quaternion(double psi, double theta, double phi) {
    // Convert Euler angles (in radians) to quaternion
    double c1 = cos(psi);
    double s1 = sin(psi);
    double c2 = cos(theta);
    double s2 = sin(theta);
    double c3 = cos(phi);
    double s3 = sin(phi);

    vector<double> q(4);

    q[0] = c1 * c2 * c3 + s1 * s2 * s3; // q0
    q[1] = s1 * c2 * c3 - c1 * s2 * s3; // q1
    q[2] = c1 * s2 * c3 + s1 * c2 * s3; // q2
    q[3] = c1 * c2 * s3 - s1 * s2 * c3; // q3

    return q;
}

vector<double> quaternion_to_euler(const VectorXd& q) {
    // Convert quaternion to Euler angles (in radians)
    double q0 = q(0);
    double q1 = q(1);
    double q2 = q(2);
    double q3 = q(3);

    double psi = atan2(2.0 * (q1 * q2 + q0 * q3), q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3);
    
    // Clamp argument to prevent asin domain errors
    double theta_arg = max(-1.0, min(1.0, -2.0 * (q1 * q3 - q0 * q2)));
    double theta = asin(theta_arg);
    
    double phi = atan2(2.0 * (q2 * q3 + q0 * q1), q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);

    return {psi, theta, phi};
}

vector<double> KalmanFilter(const MatrixXd& A, const vector<double>& z, VectorXd& x, MatrixXd& P, bool normalization, bool doUpdate) {
    MatrixXd H = MatrixXd::Identity(4, 4);
    MatrixXd Q = 0.0001 * MatrixXd::Identity(4, 4); // Process noise covariance
    MatrixXd R = 10 * MatrixXd::Identity(4, 4);     // Measurement noise covariance

    // ********Prediction Step********* //
    VectorXd x_pred = A * x;


    if (normalization) {
        double n_pred = x_pred.norm();
        if (n_pred > 1e-12) {
            x_pred /= n_pred; // keep quaternion unit-length after prediction
        }
    }

    MatrixXd P_pred = A * P * A.transpose() + Q;

    VectorXd x_upd = x_pred;  // Default: no update
    
    // ********Update Step (only if doUpdate is true)********* //
    if (doUpdate) {
        VectorXd z_vec(4);
        z_vec << z[0], z[1], z[2], z[3];
        if (normalization) {
            double n_z = z_vec.norm();
            if (n_z > 1e-12) {
                z_vec /= n_z; // ensure measurement quaternion is normalized
            }
        }

        VectorXd y = z_vec - H * x_pred; // innovation
        MatrixXd S = H * P_pred * H.transpose() + R; // innovation covariance
        MatrixXd K = P_pred * H.transpose() * S.inverse(); // Kalman gain

        x_upd = x_pred + K * y;
        if (normalization) {
            double n_upd = x_upd.norm();
            if (n_upd > 1e-12) {
                x_upd /= n_upd; // normalize updated quaternion
            }
        }
        // Update Covariance matrix using Joseph form for numerical stability
        P = (MatrixXd::Identity(4,4) - K * H) * P_pred * (MatrixXd::Identity(4,4) - K * H).transpose() + K * R * K.transpose();
    } else {
        // Prediction only: just update covariance
        P = P_pred;
    }

    // Store updated state
    x = x_upd;

    vector<double> e = quaternion_to_euler(x_upd);

    return {e[0], e[1], e[2]};
}

tuple<double, double> EulerAcceleration(double ax, double ay) {
    // Compute roll (phi) and pitch (theta) from accelerometer data
    double g = 9.81; // gravity

    // Clamp to prevent asin domain errors
    double theta_arg = max(-1.0, min(1.0, ax / g));
    double theta = asin(theta_arg);
    
    double phi_arg = max(-1.0, min(1.0, -ay / (g * cos(theta))));
    double phi = asin(phi_arg);

    return {phi, theta};
}


int main() {
    cout << "=== Kalman Filter State Prediction Example ===" << endl << endl;
    bool ignoreAccelerometer;
    cout << "Ignore accelerometer? (1 = yes, 0 = no): ";
    cin >> ignoreAccelerometer;
    
    cout << "Normalize quaternion after prediction? (1 = yes, 0 = no): ";
    cin >> normalization;  

    int NumberOfSamples = 41500;
    double dt = 0.01; // time step
    double psi = 0.0, theta = 0.0, phi = 0.0; // initial Euler angles

    vector<double> w1(NumberOfSamples);
    vector<double> w2(NumberOfSamples);
    vector<double> w3(NumberOfSamples);

    vector<double> psi_saved, theta_saved, phi_saved;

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

    for (int i = 0; i < NumberOfSamples; ++i) {
        w1[i] = w1_data[i];
        w2[i] = w2_data[i];
        w3[i] = w3_data[i];
    }
    Mat_VarFree(w1_var);
    Mat_VarFree(w2_var);
    Mat_VarFree(w3_var);
    Mat_Close(matfp);

    // Load accelerometer data if using it
    vector<double> a1(NumberOfSamples);
    vector<double> a2(NumberOfSamples);
    vector<double> a3(NumberOfSamples);

    if (!ignoreAccelerometer) {
        mat_t *matfp_accel = Mat_Open("ArsAccel.mat", MAT_ACC_RDONLY);
        if (!matfp_accel) {
            cerr << "Error: could not open ArsAccel.mat\n";
            return 1;
        }
        matvar_t *a1_var = Mat_VarRead(matfp_accel, "fx");
        matvar_t *a2_var = Mat_VarRead(matfp_accel, "fy");
        matvar_t *a3_var = Mat_VarRead(matfp_accel, "fz");

        if (!a1_var || !a2_var || !a3_var) {
            cerr << "Error: fx, fy, or fz not found in ArsAccel.mat\n";
            Mat_Close(matfp_accel);
            return 1;
        }

        double *a1_data = static_cast<double*>(a1_var->data);
        double *a2_data = static_cast<double*>(a2_var->data);
        double *a3_data = static_cast<double*>(a3_var->data);

        for (int i = 0; i < NumberOfSamples; ++i) {
            a1[i] = a1_data[i];
            a2[i] = a2_data[i];
            a3[i] = a3_data[i];
        }

        Mat_VarFree(a1_var);
        Mat_VarFree(a2_var);
        Mat_VarFree(a3_var);
        Mat_Close(matfp_accel);
    }

    // Initial state and covariance
    VectorXd x(4);
    x << 1.0, 0.0, 0.0, 0.0; // initial quaternion
    MatrixXd P = MatrixXd::Identity(4, 4);

    for (int i=0; i<NumberOfSamples; ++i) {

        // State prediction using angular velocities

        double wx = w1[i];
        double wy = w2[i];
        double wz = w3[i];

        MatrixXd B(4,4);
        B <<    0.0, -wx, -wy, -wz,
               wx,  0.0,  wz, -wy,
               wy, -wz,  0.0,  wx,
               wz,  wy, -wx,  0.0;

        MatrixXd I = MatrixXd::Identity(4,4);
        MatrixXd A = I + 0.5 * dt * B;

        if (!ignoreAccelerometer) {
            double fx = a1[i];
            double fy = a2[i];
            // double fz = a3[i];  // Not used currently

            auto [phi_acc, theta_acc] = EulerAcceleration(fx, fy);
            phi = phi_acc;
            theta = theta_acc;
        }

        // Measurement quaternion from Euler angles
        vector<double> z = euler_to_quaternion(psi, theta, phi);
        vector<double> states  = KalmanFilter(A, z, x, P, normalization, !ignoreAccelerometer);

        psi = states[0];
        theta = states[1];
        phi = states[2];

        // Store angles
        psi_saved.push_back(psi*180.0/M_PI);
        theta_saved.push_back(theta*180.0/M_PI);
        phi_saved.push_back(phi*180.0/M_PI);
    }

    // Write angels to CSV file
    if (!ignoreAccelerometer) {
        ofstream outfile("euler_angles_kf_accel.csv");
        outfile<< "iteration,psi,theta,phi\n";
        for (size_t i = 0; i < psi_saved.size(); ++i) {
            outfile << i << "," << psi_saved[i] << "," << theta_saved[i] << "," << phi_saved[i] << "\n";
        }
        outfile.close();
        cout << "Angles saved to euler_angles_kf_accel.csv\n";
    } else {
        ofstream outfile("euler_angles_kf.csv");
        outfile<< "iteration,psi,theta,phi\n";
        for (size_t i = 0; i < psi_saved.size(); ++i) {
            outfile << i << "," << psi_saved[i] << "," << theta_saved[i] << "," << phi_saved[i] << "\n";
        }
        outfile.close();
        cout << "Angles saved to euler_angles_kf.csv\n";
    }

    cout << "Final Euler angles: psi=" << psi_saved.back() << ", theta=" << theta_saved.back() << ", phi=" << phi_saved.back() << "\n";
    cout << "Run: python3 plot_euler_angles.py\n";

    return 0;
};
      