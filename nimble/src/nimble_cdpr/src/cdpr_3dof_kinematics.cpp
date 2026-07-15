#include "cdpr_model/cdpr_3dof_kinematics.hpp"

namespace PR_model{
    //Constructor
    CDPR3DOFKinematics::CDPR3DOFKinematics()
    {
    }

    //Class initialization
    void CDPR3DOFKinematics::init(float Wf, float Hf, float h, float H, float W, float w, float r, float r_pulley, float tol_lin, float tol_lin_lateral)
    {
        this->Wf = Wf;
        this->Hf = Hf;
        this->h = h;
        this->H = H;
        this->W = W;
        this->w = w;
        this->r = r;
        this->r_pulley = r_pulley;
        this->tol_lin = tol_lin;
        this->tol_lin_lateral = tol_lin_lateral;

        //Limits for End_Effector pose
        lim_Q << ((Wf - w) / 2) - tol_lin_lateral, ((Hf - h) / 2) - tol_lin, 30 * (M_PI / 180.0);
        //Limits for the lateral carriages
        lim_Yc << ((Hf - H) / 2) - tol_lin, ((Hf - H) / 2) - tol_lin;
    }

    //Inverse kinematics solution
    void CDPR3DOFKinematics::inverseKinematics(Eigen::Vector4f* L, Eigen::RowVector4f* Xee, Eigen::RowVector4f* Yee, float* y_ci, float* y_cd, Eigen::MatrixXd* vbeta, Eigen::Vector3f Q, bool crossing_cables)
    {
        Eigen::MatrixXd vbeta_temp;
        vbeta_temp.setZero(4,1);
        
        float x10 = -w/2; float x20 = -w/2; float x30 = w/2; float x40 =  w/2;
        float y10 =  h/2; float y20 = -h/2; float y30 = h/2; float y40 = -h/2;
        Eigen::RowVector4f Xee0 {x10, x20, x30, x40}; Eigen::RowVector4f Yee0 {y10, y20, y30, y40};
        float xe = Q(0); float ye= Q(1); float de = Q(2);

        float AI = tan(de);
        float BI = ye-AI*xe;

        float guia_arriba = Hf/2;
        float guia_abajo = -Hf/2;

        float x_ci = -Wf/2;
        *y_ci = AI*x_ci+BI;


        //Saturation lateral carriages
        if ((*y_ci) > lim_Yc(0))
        {
            (*y_ci) = lim_Yc(0);
        }else if ((*y_ci) < -lim_Yc(0))
        {
            (*y_ci) = -lim_Yc(0);
        }

        float x_cd = Wf/2;
        *y_cd = AI*x_cd+BI;

        //Saturation lateral carriages
        if ((*y_cd) > lim_Yc(1))
        {
            (*y_cd) = lim_Yc(1);
        }else if ((*y_cd) < -lim_Yc(1))
        {
            (*y_cd) = -lim_Yc(1);
        }

        Eigen::Matrix<float, 2, 2> Rz;  
        Rz << cos(de), -sin(de),
            sin(de),  cos(de);

        float xf1 = -W/2;       float xf2 = -W/2;
        float xf3 =  W/2;       float xf4 =  W/2;
        float yf1 =  H/2+(*y_ci);  float yf2 = -H/2+(*y_ci);
        float yf3 =  H/2+(*y_cd);  float yf4 = -H/2+(*y_cd);

        Eigen::Matrix<float, 2, 4> mat1;
        mat1.row(0) = Xee0;
        mat1.row(1) = Yee0;
            
        Eigen::Matrix<float, 2, 4> mat2;
        mat2 << xe, xe, xe, xe,
            ye, ye, ye, ye;

        Eigen::Matrix<float, 2, 4> PosFin = Rz*mat1+mat2;

        *Xee = PosFin.row(0); 
        float x1 = (*Xee)(0); float x2 = (*Xee)(1); float x3 = (*Xee)(2); float x4 = (*Xee)(3);
        *Yee = PosFin.row(1); 
        float y1 = (*Yee)(0); float y2 = (*Yee)(1); float y3 = (*Yee)(2); float y4 = (*Yee)(3);


        //Cable part between end-effector and CENTRE of carriadge
        Eigen::Vector2f p1(x1, y1), p2(x2, y2), p3(x3, y3), p4(x4, y4);
        Eigen::Vector2f p1f(xf1, yf1), p2f(xf2, yf2), p3f(xf3, yf3), p4f(xf4, yf4);

        float L1a;
        float L2a;
        float L3a;
        float L4a;

        //Cable part between end-effector and CENTRE of carriadge
        if (crossing_cables)
        {
            L1a = (p1f - p2).norm();
            L2a = (p2f - p1).norm();
            L3a = (p3f - p4).norm();
            L4a = (p4f - p3).norm();
        }else
        {
            L1a = (p1f - p1).norm();
            L2a = (p2f - p2).norm();
            L3a = (p3f - p3).norm();
            L4a = (p4f - p4).norm();
        }

        //Cable part between carriadge and y limits
        p1 << -W/2, guia_arriba; p2 << -W/2, guia_abajo; p3 << W/2, guia_arriba; p4 << W/2, guia_abajo;

        float L1b = (p1 - p1f).norm();
        float L2b = (p2 - p2f).norm();
        float L3b = (p3 - p3f).norm();
        float L4b = (p4 - p4f).norm();

        //Cable between end-effector and campling point in  carriadge's pulley
        float auxr = pow(r_pulley, 2);
        float L1a_c = sqrt(pow(L1a,2)-auxr);
        float L2a_c = sqrt(pow(L2a,2)-auxr);
        float L3a_c = sqrt(pow(L3a,2)-auxr);
        float L4a_c = sqrt(pow(L4a,2)-auxr);

        //Cable in pulley
        //Angle for contact cable
        if (crossing_cables)
        {
            vbeta_temp(0)=(M_PI/2)+atan((yf1-y2)/(xf1-x2))+atan(r_pulley/L1a_c);
            vbeta_temp(1)=(M_PI/2)+atan((yf2-y1)/-(xf2-x1))+atan(r_pulley/L2a_c);
            vbeta_temp(2)=(M_PI/2)+atan(-(yf3-y4)/(xf3-x4))+atan(r_pulley/L3a_c);
            vbeta_temp(3)=(M_PI/2)+atan((yf4-y3)/(xf4-x3))+atan(r_pulley/L4a_c);
        }else{
            vbeta_temp(0)=(M_PI/2)+atan((yf1-y1)/(xf1-x1))+atan(r_pulley/L1a_c);
            vbeta_temp(1)=(M_PI/2)+atan((yf2-y2)/-(xf2-x2))+atan(r_pulley/L2a_c);
            vbeta_temp(2)=(M_PI/2)+atan(-(yf3-y3)/(xf3-x3))+atan(r_pulley/L3a_c);
            vbeta_temp(3)=(M_PI/2)+atan((yf4-y4)/(xf4-x4))+atan(r_pulley/L4a_c);
        }

        float L1p=r_pulley*vbeta_temp(0);
        float L2p=r_pulley*vbeta_temp(1);
        float L3p=r_pulley*vbeta_temp(2);
        float L4p=r_pulley*vbeta_temp(3);

        *vbeta = vbeta_temp;

        //Cable total length
        *L << L1a_c+L1p+L1b, L2a_c+L2p+L2b, L3a_c+L3p+L3b, L4a_c+L4p+L4b;
    }

    //Compute the forward kinematics based on a link lengths
    Eigen::Vector3f CDPR3DOFKinematics::forwardKinematics(Eigen::Vector4f link_lengths, Eigen::Vector3f Q_ant, bool crossing_cables)
    {
        //Compute the forward kinematics
        Eigen::Vector3f Q;

        //PARAMETERS FOR THE NEWTON RAPHSON
        //maximun tolerance
        const float tol = 1e-7;
        //Maximun iteration
        const int iter = 30;

        //Update the initial conditions for the FKP
        Q = Q_ant;

        float error = ConstEcPose(link_lengths, Q, crossing_cables).norm();

        int i = 1;

        Eigen::Vector4f f;
        Eigen::MatrixXf J;
        //NEWTON RAPHSON ITERACTION  METHOD
        while(error > tol)
        {
            //Constraint equations evaluation
            f=ConstEcPose(link_lengths, Q, crossing_cables);
            /*RCLCPP_INFO(this->get_logger(), "f0: %f", f(0));
            RCLCPP_INFO(this->get_logger(), "f1: %f", f(1));
            RCLCPP_INFO(this->get_logger(), "f2: %f", f(2));
            RCLCPP_INFO(this->get_logger(), "f3: %f", f(3));*/
            //Error for the actual solution
            error=f.norm();
            //Forward Jacobian
            J=FJacobian(Q, crossing_cables);
            /*RCLCPP_INFO(this->get_logger(), "J0: %f %f %f", J(0,0), J(0,1), J(0,2));
            RCLCPP_INFO(this->get_logger(), "J1: %f %f %f", J(1,0), J(1,1), J(1,2));
            RCLCPP_INFO(this->get_logger(), "J2: %f %f %f", J(2,0), J(2,1), J(2,2));
            RCLCPP_INFO(this->get_logger(), "J3: %f %f %f", J(3,0), J(3,1), J(3,2));*/
            //Calculate the gradient tendency
            Eigen::Matrix<float, 1, 3> delta_J = J.completeOrthogonalDecomposition().pseudoInverse() * f;
            //Calculate the new solution
            Eigen::MatrixXf Q_n=Q-(delta_J.transpose());
            //Update the FK solution
            Q=Q_n;
            //Increase the current iteration
            i=i+1;
            //RCLCPP_INFO(this->get_logger(), "Error: %f", error);
            //Conditions for avoid stuck in while loop
            if (i>iter)
            {
                break;
            }
            
        }

        //Return the forward kinematics
        return Q;
    }
    
    //Compute Constraint kinematics ecuations
    Eigen::Vector4f CDPR3DOFKinematics::ConstEcPose(Eigen::Vector4f link_lengths, Eigen::Vector3f Q, bool crossing_cables)
    {
        //Pass the end-effector pose
        float x_e = Q(0);
        float y_e = Q(1);
        float psi = Q(2);

        //Initial variable for constraint equations
        Eigen::Vector4f f;

        //Constraint kinematics ecuations
        if (crossing_cables)
        {
            //Cable crossing
            f << link_lengths(0) - sqrt(pow(-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2, 2) + pow(tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2, 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 + atan((-cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) - H) / (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e)) + atan(r_pulley * pow(pow(-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2, 2) + pow(tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2, 2) - pow(r_pulley, 2), -0.5))) - sqrt(pow((Wf + 2 * x_e) * tan(psi) + Hf - H - 2 * y_e, 2)) / 2,
                 link_lengths(1) - sqrt(pow(-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2, 2) + pow(tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2, 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 - atan((cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) + H) / (-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e)) + atan(r_pulley * pow(pow(-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2, 2) + pow(tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2, 2) - pow(r_pulley, 2), -0.5))) - sqrt(pow((-Wf - 2 * x_e) * tan(psi) + Hf - H + 2 * y_e, 2)) / 2,
                 link_lengths(2) - sqrt(pow(Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2, 2) + pow(tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2, 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 + atan((-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) - H) / (-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e)) + atan(r_pulley * pow(pow(Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2, 2) + pow(tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2, 2) - pow(r_pulley, 2), -0.5))) - sqrt(pow((-Wf + 2 * x_e) * tan(psi) + Hf - H - 2 * y_e, 2)) / 2,
                 link_lengths(3) - sqrt(pow(Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2, 2) + pow(tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2, 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 + atan((-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf - 2 * x_e) - H) / (sin(psi) * h - cos(psi) * w + Wf - 2 * x_e)) + atan(r_pulley * pow(pow(Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2, 2) + pow(tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2, 2) - pow(r_pulley, 2), -0.5))) - sqrt(pow(tan(psi) * (Wf - 2 * x_e) + Hf - H + 2 * y_e, 2)) / 2;
        }
        else{
            //Cable not crossing
            f << link_lengths(0) - sqrt(pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 - atan((-cos(psi) * h + sin(psi) * w + (-Wf - 2 * x_e) * tan(psi) + H) / (-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e)) + atan(r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)))) - sqrt(pow((tan(psi) * (Wf + 2 * x_e) + Hf - H - (2 * y_e)), 2)) / 2, 
                 link_lengths(1) - sqrt(pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 - atan((-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf + 2 * x_e) + H) / (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e)) + atan(r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)))) - sqrt(pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)) / 2,
                 link_lengths(2) - sqrt(pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 - atan((-cos(psi) * h - sin(psi) * w + (Wf - 2 * x_e) * tan(psi) + H) / (sin(psi) * h - cos(psi) * w + Wf - 2 * x_e)) + atan(r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)))) - sqrt(pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)) / 2,
                 link_lengths(3) - sqrt(pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) - r_pulley * (M_PI / 2 - atan((-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) + H) / (-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e)) + atan(r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)))) - sqrt(pow(((Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)) / 2;            
        }
    
        return f;
    }

    //Compute Forward Jacobian
    Eigen::Matrix<float, 4, 3> CDPR3DOFKinematics::FJacobian(Eigen::Vector3f Q, bool crossing_cables)
    {
        //Pass the end-effector pose
        float x_e = Q(0);
        float y_e = Q(1);
        float psi = Q(2);

        //Forward Jacobian
        Eigen::Matrix<float, 4, 3> J;

        if (crossing_cables)
        {
            //Cable crossing
            J << -pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * ((2 * tan(psi) / (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e) - 2 * (-cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) - H) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2)) / (pow((-cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) - H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * ((Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)) * tan(psi), -pow((pow(((Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * (-4 * (Wf + 2 * x_e) * tan(psi) - 4 * Hf + 4 * H + (8 * y_e)) / 4,-pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2) * (-sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 - sin(psi) * h / 2)) / 2 - r_pulley * (((sin(psi) * h - cos(psi) * w + (Wf + 2 * x_e) * (pow(tan(psi), 2) + 1)) / (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e) - (-cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) - H) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) * (cos(psi) * h + sin(psi) * w)) / (pow((-cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) - H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2) * (-sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 - sin(psi) * h / 2)) / (pow(r_pulley,2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * ((Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)) * (Wf + 2 * x_e) * (pow(tan(psi), 2) + 1) / 2,
                -pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * (-(2 * tan(psi) / (-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e) - 2 * (cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) + H) / pow((-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2)) / (pow((cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) + H), 2) / pow((-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) + pow((pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)) * tan(psi),-pow((pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * (4 * (-Wf - 2 * x_e) * tan(psi) + 4 * Hf - 4 * H + (8 * y_e)) / 4,-pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2) * (-sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 + sin(psi) * h / 2)) / 2 - r_pulley * (-((-sin(psi) * h - cos(psi) * w + (Wf + 2 * x_e) * (pow(tan(psi), 2) + 1)) / (-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e) - (cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) + H) / pow((-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) * (-cos(psi) * h + sin(psi) * w)) / (pow((cos(psi) * h - sin(psi) * w + (Wf + 2 * x_e) * tan(psi) + H), 2) / pow((-sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2) * (-sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 + sin(psi) * h / 2)) / (pow(r_pulley, 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)) * (-Wf - 2 * x_e) * (pow(tan(psi), 2) + 1) / 2,
                -pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (sin(psi) * h + cos(psi) * w - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * ((2 * tan(psi) / (-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e) + 2 * (-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) - H) / pow((-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e), 2)) / (pow((-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) - H), 2) / pow((-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (sin(psi) * h + cos(psi) * w - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)) * tan(psi),-pow((pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * (-4 * (-Wf + 2 * x_e) * tan(psi) - 4 * Hf + 4 * H + (8 * y_e)) / 4,-pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2) * (sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 - sin(psi) * h / 2)) / 2 - r_pulley * (((sin(psi) * h + cos(psi) * w + (-Wf + 2 * x_e) * (pow(tan(psi), 2) + 1)) / (-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e) - (-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) - H) / pow((-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e), 2) * (-cos(psi) * h + sin(psi) * w)) / (pow((-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) - H), 2) / pow((-cos(psi) * w - sin(psi) * h + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2) * (sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 - sin(psi) * h / 2)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)) * (-Wf + 2 * x_e) * (pow(tan(psi), 2) + 1) / 2,
                -pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (cos(psi) * w - sin(psi) * h - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * ((-2 * tan(psi) / (sin(psi) * h - cos(psi) * w + Wf - 2 * x_e) + 2 * (-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf - 2 * x_e) - H) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2)) / (pow((-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf - 2 * x_e) - H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (cos(psi) * w - sin(psi) * h - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) + pow((pow((tan(psi) * (Wf - 2 * x_e) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * (tan(psi) * (Wf - 2 * x_e) + Hf - H + (2 * y_e)) * tan(psi),-pow((pow((tan(psi) * (Wf - 2 * x_e) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * (4 * tan(psi) * (Wf - 2 * x_e) + 4 * Hf - 4 * H + (8 * y_e)) / 4,-pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2) * (sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 + sin(psi) * h / 2)) / 2 - r_pulley * (((sin(psi) * h - cos(psi) * w + (pow(tan(psi), 2) + 1) * (Wf - 2 * x_e)) / (sin(psi) * h - cos(psi) * w + Wf - 2 * x_e) - (-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf - 2 * x_e) - H) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2)* (cos(psi) * h + sin(psi) * w)) / (pow((-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf - 2 * x_e) - H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3/ 2)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2) * (sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 + sin(psi) * h / 2)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow((tan(psi) * (Wf - 2 * x_e) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * (tan(psi) * (Wf - 2 * x_e) + Hf - H + (2 * y_e)) * (pow(tan(psi), 2) + 1) * (Wf - 2 * x_e) / 2;
        }
        else{
            //Cable not crossing
            J << -pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * (-(-2 * tan(psi) / (-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e) - 2 * (-cos(psi) * h + sin(psi) * w + (-Wf - 2 * x_e) * tan(psi) + H) / pow((-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e), 2)) / (pow((-cos(psi) * h + sin(psi) * w + (-Wf - 2 * x_e) * tan(psi) + H), 2) / pow((-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow((tan(psi) * (Wf + 2 * x_e) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * (tan(psi) * (Wf + 2 * x_e) + Hf - H - (2 * y_e)) * tan(psi), -pow((pow((tan(psi) * (Wf + 2 * x_e) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * (-4 * tan(psi) * (Wf + 2 * x_e) - 4 * Hf + 4 * H + (8 * y_e)) / 4, -pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2) * (-sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 + sin(psi) * h / 2)) / 2 - r_pulley * (-((sin(psi) * h + cos(psi) * w + (-Wf - 2 * x_e) * (pow(tan(psi), 2) + 1)) / (-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e) - (-cos(psi) * h + sin(psi) * w + (-Wf - 2 * x_e) * tan(psi) + H) / pow((-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e), 2) * (sin(psi) * w - cos(psi) * h)) / (pow((-cos(psi) * h + sin(psi) * w + (-Wf - 2 * x_e) * tan(psi) + H), 2) / pow((-cos(psi) * w - sin(psi) * h + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2) * (-sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 + sin(psi) * h / 2)) / (pow(r_pulley , 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) + H / 2 + sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow((tan(psi) * (Wf + 2 * x_e) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * (tan(psi) * (Wf + 2 * x_e) + Hf - H - (2 * y_e)) * (pow(tan(psi), 2) + 1) * (Wf + 2 * x_e) / 2,
                 -pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * (-(2 * tan(psi) / (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e) - 2 * (-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf + 2 * x_e) + H) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2)) / (pow((-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf + 2 * x_e) + H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e - 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) + pow((pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)) * tan(psi), -pow((pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * (4 * (-Wf - 2 * x_e) * tan(psi) + 4 * Hf - 4 * H + (8 * y_e)) / 4, -pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2) * (-sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 - sin(psi) * h / 2)) / 2 - r_pulley * (-((sin(psi) * h - cos(psi) * w + (pow(tan(psi), 2) + 1) * (Wf + 2 * x_e)) / (sin(psi) * h - cos(psi) * w + Wf + 2 * x_e) - (-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf + 2 * x_e) + H) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) * (cos(psi) * h + sin(psi) * w)) / (pow((-cos(psi) * h - sin(psi) * w + tan(psi) * (Wf + 2 * x_e) + H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf + 2 * x_e), 2) + 1) - r_pulley * pow((pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (2 * (-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2) * (-sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (-Wf / 2 - x_e) + cos(psi) * w / 2 - sin(psi) * h / 2)) / (pow(r_pulley, 2) / (pow((-Wf / 2 - x_e + cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (-Wf / 2 - x_e) - H / 2 + sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)) * (-Wf - 2 * x_e) * (pow(tan(psi), 2) + 1) / 2,
                 -pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (cos(psi) * w - sin(psi) * h - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * (-(-2 * tan(psi) / (sin(psi) * h - cos(psi) * w + Wf - 2 * x_e) + 2 * (-cos(psi) * h - sin(psi) * w + (Wf - 2 * x_e) * tan(psi) + H) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2)) / (pow((-cos(psi) * h - sin(psi) * w + (Wf - 2 * x_e) * tan(psi) + H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (cos(psi) * w - sin(psi) * h - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)) * tan(psi), -pow((pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * (-4 * (-Wf + 2 * x_e) * tan(psi) - 4 * Hf + 4 * H + (8 * y_e)) / 4, -pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2) * (sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 + sin(psi) * h / 2)) / 2 - r_pulley * (-((sin(psi) * h - cos(psi) * w + (Wf - 2 * x_e) * (pow(tan(psi), 2) + 1)) / (sin(psi) * h - cos(psi) * w + Wf - 2 * x_e) - (-cos(psi) * h - sin(psi) * w + (Wf - 2 * x_e) * tan(psi) + H) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) * (cos(psi) * h + sin(psi) * w)) / (pow((-cos(psi) * h - sin(psi) * w + (Wf - 2 * x_e) * tan(psi) + H), 2) / pow((sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2) * (sin(psi) * w / 2 + cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 + sin(psi) * h / 2)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 + sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) + H / 2 - sin(psi) * w / 2 - cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)), 2)), (-1.0 / 2.0)) * ((-Wf + 2 * x_e) * tan(psi) + Hf - H - (2 * y_e)) * (-Wf + 2 * x_e) * (pow(tan(psi), 2) + 1) / 2,
                 -pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (cos(psi) * w + sin(psi) * h - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / 2 - r_pulley * (-(2 * tan(psi) / (-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e) + 2 * (-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) + H) / pow((-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2)) / (pow((-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) + H), 2) / pow((-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (cos(psi) * w + sin(psi) * h - Wf + 2 * x_e - 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * tan(psi)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) + pow((pow(((Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * ((Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)) * tan(psi), -pow((pow(((Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * (4 * (Wf - 2 * x_e) * tan(psi) + 4 * Hf - 4 * H + (8 * y_e)) / 4, -pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-1.0 / 2.0)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2) * (sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 - sin(psi) * h / 2)) / 2 - r_pulley * (-((sin(psi) * h + cos(psi) * w + (-Wf + 2 * x_e) * (pow(tan(psi), 2) + 1)) / (-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e) - (-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) + H) / pow((-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) * (sin(psi) * w - cos(psi) * h)) / (pow((-cos(psi) * h + sin(psi) * w + (-Wf + 2 * x_e) * tan(psi) + H), 2) / pow((-sin(psi) * h - cos(psi) * w + Wf - 2 * x_e), 2) + 1) - r_pulley * pow((pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)), (-3 / 2)) * (2 * (Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2) * (sin(psi) * w / 2 - cos(psi) * h / 2) + 2 * (tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2) * ((pow(tan(psi), 2) + 1) * (Wf / 2 - x_e) - cos(psi) * w / 2 - sin(psi) * h / 2)) / (pow(r_pulley, 2) / (pow((Wf / 2 - x_e - cos(psi) * w / 2 - sin(psi) * h / 2), 2) + pow((tan(psi) * (Wf / 2 - x_e) - H / 2 - sin(psi) * w / 2 + cos(psi) * h / 2), 2) - pow(r_pulley, 2)) + 1) / 2) - pow((pow(((Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)), 2)), (-1.0 / 2.0)) * ((Wf - 2 * x_e) * tan(psi) + Hf - H + (2 * y_e)) * (Wf - 2 * x_e) * (pow(tan(psi), 2) + 1) / 2;
        }

        return J;
    }

    //Joint position reference filter initialization
    void CDPR3DOFKinematics::initJointFilter(float Ts, float tau)
    {
        tau_joint_filter = tau;
        alpha_joint_filter = Ts/(tau+Ts);
        joint_filter_init = true;
    }

    //Joint position filter
    Eigen::Vector4f CDPR3DOFKinematics::JointFilter(Eigen::Vector4f q)
    {   
        //Joint filter initialization
        if (joint_filter_init)
        {
            q_ant_filt = q;
            joint_filter_init = false;
        }
        
        //Calculate the filtered value
        Eigen::Vector4f q_filt = alpha_joint_filter*q + (1.0-alpha_joint_filter)*q_ant_filt;
        
        //Update the previous value in output
        q_ant_filt = q_filt;
        
        return q_filt;
    }

    //End effector pose referece filter initialization
    void CDPR3DOFKinematics::initPoseFilter(float Ts, float tau)
    {
        tau_pose_filter = tau;
        alpha_pose_filter = Ts/(tau+Ts);
        pose_filter_init = true;
    }

    //End effector pose filter
    Eigen::Vector3f CDPR3DOFKinematics::PoseFilter(Eigen::Vector3f Q)
    {   
        //Pose filter initialization
        if (pose_filter_init)
        {
            Q_ant_filter = Q;
            pose_filter_init = false;
        }
        
        //Calculate the filtered value
        Eigen::Vector3f Q_filt = alpha_pose_filter*Q + (1.0-alpha_pose_filter)*Q_ant_filter;
        
        //Update the previous value in output
        Q_ant_filter = Q_filt;
        
        return Q_filt;
    }
    
    //Cartesian pose saturation
    Eigen::Vector3f CDPR3DOFKinematics::PoseSaturation(Eigen::Vector3f Q)
    {
        Eigen::Vector3f Q_sat = Q;

        //Y saturation
        if (Q_sat(0)>lim_Q(0))
        {
            Q_sat(0)=lim_Q(0);
        }else if (Q_sat(0)<-lim_Q(0))
        {
            Q_sat(0)=-lim_Q(0);
        }
            
        //Z saturation
        if (Q_sat(1)>lim_Q(1))
        {
            Q_sat(1)=lim_Q(1);
        }else if (Q_sat(1)<-lim_Q(1))
        {
            Q_sat(1)=-lim_Q(1);
        }

        //Psi saturation
        if (Q_sat(2)>lim_Q(2))
        {
            Q_sat(2)=lim_Q(2);
        }else if (Q_sat(2)<-lim_Q(2))
        {
            Q_sat(2)=-lim_Q(2);
        }
        
        return Q_sat;
    }
}