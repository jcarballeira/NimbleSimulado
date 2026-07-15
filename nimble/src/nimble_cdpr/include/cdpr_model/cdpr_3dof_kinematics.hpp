#ifndef CDPR_3DOF_KINEMATICS_HPP
#define CDPR_3DOF_KINEMATICS_HPP

#include <Eigen/Dense>
#include <cmath>

namespace PR_model{
    class CDPR3DOFKinematics {
        public:
            CDPR3DOFKinematics();
        
            //initialize class parameters
            void init(float Wf, float Hf, float h, float H, float W, float w, float r, float r_pulley, float tol_lin, float tol_lin_lateral);
        
            //Inverse kinematics solution
            void inverseKinematics(Eigen::Vector4f* L, Eigen::RowVector4f* Xee, Eigen::RowVector4f* Yee, float* y_ci, float* y_cd, Eigen::MatrixXd* vbeta, Eigen::Vector3f Q, bool crossing_cables = false);
            
            //Compute the forward kinematics based on a link lengths
            Eigen::Vector3f forwardKinematics(Eigen::Vector4f link_lengths, Eigen::Vector3f Q_ant, bool crossing_cables = false);
            //Constraint kinematics ecuations
            Eigen::Vector4f ConstEcPose(Eigen::Vector4f link_lengths, Eigen::Vector3f Q, bool crossing_cables);
            //Forward Jacobian
            Eigen::Matrix<float, 4, 3> FJacobian(Eigen::Vector3f Q, bool crossing_cables);

            //Joint position reference filter initialization
            void initJointFilter(float Ts, float tau);
            //Joint position reference filter
            Eigen::Vector4f JointFilter(Eigen::Vector4f q);
            //End effector pose reference filter initialization
            void initPoseFilter(float Ts, float tau);
            //End effector pose reference filter
            Eigen::Vector3f PoseFilter(Eigen::Vector3f Q);
            //End effector pose saturation
            Eigen::Vector3f PoseSaturation(Eigen::Vector3f Q);
        
        private:
            // Parameters
            float Wf;
            float Hf;
            float h; //31
            float H; 
            float W;
            float w; //171
            float r; //Cable collector next to the motor
            float r_pulley; //Pulley at the end of the cable

            //Joint position filter parameters
            //Alpha for the filter
            float alpha_joint_filter{0.5};
            //Time constat for the filter
            float tau_joint_filter{0.1};
            //Filter initialized flag
            bool joint_filter_init{true};
            //Previous pose filtered
            Eigen::Vector4f q_ant_filt{0.0, 0.0, 0.0, 0.0};
            
            //Pose filter parameters
            //Alpha for the filter
            float alpha_pose_filter{0.5};
            //Time constat for the filter
            float tau_pose_filter{0.1};
            //Filter initialized flag
            bool pose_filter_init{true};
            //Previous pose filtered
            Eigen::Vector3f Q_ant_filter{0.0, 0.0, 0.0};
            
            //Tolerance in vertical limits
            float tol_lin;
            //Tolerance in horizontal limits
            float tol_lin_lateral;
        
            // Limits for End_Effector pose
            Eigen::RowVector3f lim_Q;
        
            // Limits for the lateral carriages
            Eigen::RowVector2f lim_Yc;
    };
}

#endif // CDPR_3DOF_KINEMATICS_HPP