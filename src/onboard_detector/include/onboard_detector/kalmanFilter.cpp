/*
	FILE: kalman_filter.cpp
	--------------------------------------
	function definition of kalman_filter velocity estimator
*/
#include <onboard_detector/kalmanFilter.h>
#include <iostream>
using Eigen::MatrixXd;

namespace onboardDetector{
    kalman_filter::kalman_filter()
    {
        this->is_initialized = false;
    }

    void kalman_filter::setup(const MatrixXd& states, const MatrixXd& A, const MatrixXd& B, const MatrixXd& H, const MatrixXd& P, const MatrixXd& Q, const MatrixXd& R)
    {
        this->states = states;
        this->A = A;
        this->B = B;
        this->H = H;
        this->P = P;
        this->Q = Q;
        this->R = R;
        this->is_initialized = true;
    }

    void kalman_filter::setA(const MatrixXd& A)
    {
        this->A = A;
    }

    void kalman_filter::estimate(const MatrixXd& z, const MatrixXd& u)
    {
        // 检查矩阵维度是否匹配
        if (this->A.rows() != this->states.rows() || this->A.cols() != this->states.rows()) {
            std::cerr << "ERROR in KF predict step: A matrix dimension mismatch. A is " 
                      << this->A.rows() << "x" << this->A.cols() 
                      << ", states is " << this->states.rows() << "x" << this->states.cols() << std::endl;
            return;
        }
        
        if (this->B.rows() != this->states.rows() || this->B.cols() != u.rows()) {
            std::cerr << "ERROR in KF predict step: B or u matrix dimension mismatch. B is " 
                      << this->B.rows() << "x" << this->B.cols() 
                      << ", u is " << u.rows() << "x" << u.cols() << std::endl;
            return;
        }
        
        // predict
        this->states = this->A * this->states + this->B * u;
        
        if (this->A.rows() != this->P.rows() || this->A.cols() != this->P.cols()) {
            std::cerr << "ERROR in KF predict step: A and P matrix dimension mismatch. A is " 
                      << this->A.rows() << "x" << this->A.cols() 
                      << ", P is " << this->P.rows() << "x" << this->P.cols() << std::endl;
            return;
        }
        
        this->P = this->A * this->P * this->A.transpose() + this->Q;

        // cout << "prediction: " << endl;
        // cout << this->states << endl;

        // 检查更新步骤的矩阵维度
        if (this->H.rows() != z.rows() || this->H.cols() != this->states.rows()) {
            std::cerr << "ERROR in KF update step: H matrix dimension mismatch. H is " 
                      << this->H.rows() << "x" << this->H.cols() 
                      << ", states is " << this->states.rows() << "x" << this->states.cols() 
                      << ", z is " << z.rows() << "x" << z.cols() << std::endl;
            return;
        }
        
        // update
        MatrixXd S = this->R + this->H * this->P * this->H.transpose(); // innovation matrix
        MatrixXd K = this->P * this->H.transpose() * S.inverse(); // kalman gain
 
        this->states = this->states + K * (z - this->H * this->states);
        this->P = (MatrixXd::Identity(this->P.rows(),this->P.cols()) - K * this->H) * this->P;
    }

    double kalman_filter::output(int state_index)
    {
        if(this->is_initialized)
        {
            return this->states(state_index, 0);
        }
        else
        {
            return 0;
        }
    }
    
    int kalman_filter::getStateSize() const
    {
        if(this->is_initialized)
        {
            return this->states.rows();
        }
        else
        {
            return 0;
        }
    }
}