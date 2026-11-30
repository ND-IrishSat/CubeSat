#include <iostream>
#include <vector>
#include "eigenaxis_gains.hpp"

//------------------------ LINEAR ALGEBRA MULTIPLICATION -----------------------//

// would be good to move this to global lin alg library later

using vec3d = std::vector<double>;
using matrix3d = std::vector<std::vector<double>>;

// vector addition
vec3d vec_add(const vec3d& vec1, const vec3d& vec2)
{
    return {vec1[0] + vec2[0], vec1[1] + vec2[1]};
}

// vector addition
vec3d vec_subtract(const vec3d& vec1, const vec3d& vec2)
{
    return {vec1[0] - vec2[0], vec1[1] - vec2[1]};
}

// vector multiplication
vec3d vec_multiply(const vec3d& vec1, const vec3d& vec2)
{
    return {vec1[0] * vec2[0], vec1[1] * vec2[1], vec1[2] * vec2[2]};
}

// matrix/vector multiplication (assumed matrix goes first)
vec3d mat_vec_multiply(const matrix3d& m, const vec3d& v)
{
    double first_row = m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2];
    double second_row = m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2];
    double third_row = m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2];
    
    return {first_row, second_row, third_row};
}

// matrix/matrix multiplication
matrix3d matrix_multiply(const matrix3d& p, const matrix3d& m)
{
    // compute 0-th row of the resulting matrix
    double id_0_0 = m[0][0] * p[0][0] + m[0][1] * p[1][0] + m[0][2] * p[2][0];
    double id_0_1 = m[0][0] * p[0][1] + m[0][1] * p[1][1] + m[0][2] * p[2][1];
    double id_0_2 = m[0][0] * p[0][2] + m[0][1] * p[1][2] + m[0][2] * p[2][2];

    // 1-st row
    double id_1_0 = m[1][0] * p[0][0] + m[1][1] * p[1][0] + m[1][2] * p[2][0];
    double id_1_1 = m[1][0] * p[0][1] + m[1][1] * p[1][1] + m[1][2] * p[2][1];
    double id_1_2 = m[1][0] * p[0][2] + m[1][1] * p[1][2] + m[1][2] * p[2][2];
    
    // 2-nd row
    double id_2_0 = m[2][0] * p[0][0] + m[2][1] * p[1][0] + m[2][2] * p[2][0];
    double id_2_1 = m[2][0] * p[0][1] + m[2][1] * p[1][1] + m[2][2] * p[2][1];
    double id_2_2 = m[2][0] * p[0][2] + m[2][1] * p[1][2] + m[2][2] * p[2][2];

    return {{id_0_0, id_0_1, id_0_2},
            {id_1_0, id_1_1, id_1_2},
            {id_2_0, id_2_1, id_2_2}};
}


//--------------------------- EIGENAXIS CONTROLLER CLASS ------------------------//

class eigenaxis
{
    private:
        vec omega;
        matrix skew;
        matrix  D; // constant gain matrix to multiply angular velocity
        matrix K; // constant gain matrix to multiply the reference quaternion

    public:
        eigenaxis(matrix D_input, matrix K_input)
        : omega(omega), skew({{0,0,0},{0,0,0},{0,0,0}}), D(D_input), K(K_input) {}

        double update_eigenaxis(std::vector<float> omega, vec q_curr, vec q_desired)
        {
            std::vector<std::vector<float>> skew = {{0, -omega[2], omega[1]}, 
                                                    {omega[2], 0, -omega[0]},
                                                    {-omega[1], omega[0], 0}};

            matrix mat_skew = matrix(skew);
        
            vec q_error= quaternion_calculator(q_curr, q_desired);

            float control_signal = -mat_skew * sat.body.J * omega - D * omega - K * q_error;

            return control_signal;
        }
                
        vec quaternion_calculator(vec current_q, vec commanded_q)
        {   
            // define for ease of scripting commanded matrix
            vec q = commanded_q;

            // compute matrix in formula for error quaternion
            matrix commanded_matrix = {{q[3], q[2], -q[1], -q[0]},
                                       {-q[2], q[3], q[0], -q[1]},
                                       {q[1], -q[0], q[3], -q[2]},
                                       {q[0], q[1], q[2], q[3]}};

            vec error_quaternion = commanded_matrix * current_q;

            return error_quaternion;
        }
};

//------------------------- NUMERICAL INTEGRATOR -------------------------//

std::vector<double> rk4(std::vector<double> deriv_state)
{


}

//------------------------- SIMULATION ---------------------------------------//
int main()
{
    matrix D = {{0, 1, 1},
                {1,3,4},
                {4,1,2}};
                 
    matrix K = {{5, 2, 1},
                {4,3,3},
                {4,6,1}};

    eigenaxis test1d = eigenaxis(D, K);
    vec curr_quat_attitude = {0,0,0,0};
    vec des_quat_attitude = {}; // need conversion for this euler angle to quaternion 
    
    vec state = {theta, omega};
    double dt = 0.05;
    double sim_time = 500;

    // main simulation loop
    for (double time = 0.0; time < sim_time; time += 0.1)
    {
        double control_signal = test1d.update_eigenaxis(omega);
        vec ang_accel = skew * J * omega + control_signal;
        curr_quat_attitude += ang_accel * dt; 

        test1d.quaternion_calculator(curr_q, comm_q)

        if (curr_quat_attitude - des_quat_attitude)
        {
            // throw std::runtime_error("The target has been reached");
            std::cout << "The desired quaternion attitude has been reached" << std::endl;
            break;
        }
    }

    std::cout << "Desired quaternion reference attitude " << des_quat_attitude << std::endl;
    std::cout << "Final quaternion representation is " << curr_quat_attitude << std::endl;

    return 0;
}
