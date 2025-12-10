/**
 * This file is part of ArmarX.
 *
 * ArmarX is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * ArmarX is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * @package    component_tutorials::ArmarXObjects::hand_eye_data_collector
 * @author     ol1584_islam ( ol1584_islam at partner dot kit dot edu )
 * @date       2025
 * @copyright  http://www.gnu.org/licenses/gpl-2.0.txt
 *             GNU General Public License
 */


#pragma once


// #include <mutex>

#include <ArmarXCore/core/Component.h>

#include <mutex>
#include <optional>
#include <vector>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>

#include <ArmarXCore/core/Component.h>
#include <ArmarXCore/core/services/tasks/TaskUtil.h>
#include <ArmarXGui/libraries/ArmarXGuiComponentPlugins/LightweightRemoteGuiComponentPlugin.h>
#include <RobotAPI/libraries/RobotAPIComponentPlugins/RobotStateComponentPlugin.h>
#include <VisionX/interface/components/ArMarkerLocalizerInterface.h>



// #include <component_tutorials/components/hand_eye_data_collector/ComponentInterface.h>


namespace component_tutorials::components::hand_eye_data_collector
{
    
    /**
     * @brief Collects A/B matrices for hand–eye calibration and writes JSON.
     *
     * A_cam_to_marker = marker pose in camera frame (T_C->M)
     * B_base_to_neck  = neck pose in base frame (T_B->N)
     */


    class Component :
        virtual public armarx::Component,
        virtual public armarx::RobotStateComponentPluginUser,
        virtual public armarx::LightweightRemoteGuiComponentPluginUser
        // virtual public armarx::ArVizComponentPluginUser
    {
    public:

        using RobotState = RobotStateComponentPluginUser;
        /// @see armarx::ManagedIceObject::getDefaultName()
        std::string getDefaultName() const override;

        /// Get the component's default name.
        static std::string GetDefaultName();


    protected:

        /// @see PropertyUser::createPropertyDefinitions()
        armarx::PropertyDefinitionsPtr createPropertyDefinitions() override;

        /// @see armarx::ManagedIceObject::onInitComponent()
        void onInitComponent() override;

        /// @see armarx::ManagedIceObject::onConnectComponent()
        void onConnectComponent() override;

        /// @see armarx::ManagedIceObject::onDisconnectComponent()
        void onDisconnectComponent() override;

        /// @see armarx::ManagedIceObject::onExitComponent()
        void onExitComponent() override;


        
        void createRemoteGuiTab();

        void RemoteGui_update() override;
        


    private:

        // Main loop
        void run();

        // Called when a new localization arrives
        // void onLocalizationResult(const Eigen::Matrix4f& markerPoseInCamera);

        // Data ops
        void addSample();
        void deleteLatestSample();
        void saveJson();
        void clearSamples();

        // Helpers
        static std::array<std::array<float,4>,4> toArray4x4(const Eigen::Matrix4f& T);
        Eigen::Matrix4f neckInBaseFrame(const VirtualRobot::RobotPtr& robot,
                                               const std::string& baseNode,
                                               const std::string& neckNode);

        Eigen::Matrix4f rgbInCalibrationFrame(const VirtualRobot::RobotPtr& robot,
                                               const std::string& rgbNodename,
                                               const std::string& calibrationNodeName);



        static Eigen::Matrix4f averageTransformMarkley(const std::vector<Eigen::Matrix4f>& Ts);
        static Eigen::Matrix3f averageRotationMarkley(const std::vector<Eigen::Matrix3f>& Rs);

        // Compute geodesic angle (deg) between Rref and R
        static float rot_angle_deg(const Eigen::Matrix3f& Rref, const Eigen::Matrix3f& R);

        // One-pass outlier rejection for a set of SE(3) samples
        std::vector<Eigen::Matrix4f> gate_se3_burst(const std::vector<Eigen::Matrix4f>& Ts,
                                                          float max_rot_deg ,
                                                          float max_trans_mm,
                                                          const std::string& tag = {});
        
        //for solving and getting the extrinsic transform from the json
        // data loading & solving
        void load_json(const std::string& json_path);
        void solve_AX_equals_XB();
        void save_result() const;
        void refine_x_nonlin(int max_iters, double rot_w, double trans_w);
        void remove_small_motion_pairs(double min_rot_deg, double min_trans_mm);
        void reject_outliers_by_residual(double rot_factor, double trans_factor);

    public:
        // math helpers
        static Eigen::Vector3d so3_log(const Eigen::Matrix3d& R);
        Eigen::Matrix4d to_matrix4d(const std::vector<std::vector<double>>& m) const;
        static void decompose(const Eigen::Matrix4d& T, Eigen::Matrix3d& R, Eigen::Vector3d& t);

        inline double median(std::vector<double> v)
        {
            if (v.empty()) return 0.0;
            size_t n = v.size();
            size_t mid = n / 2;
            std::nth_element(v.begin(), v.begin() + mid, v.end());
            double m = v[mid];
            if (n % 2 == 0) {
                std::nth_element(v.begin(), v.begin() + mid - 1, v.end());
                m = 0.5 * (m + v[mid - 1]);
            }
            return m;
        }



        // ---- small SO(3)/SE(3) utilities (Eigen) ----
        inline Eigen::Matrix3d skew(const Eigen::Vector3d& w) {
            Eigen::Matrix3d W; W <<   0, -w.z(),  w.y(),
                                    w.z(),   0 , -w.x(),
                                   -w.y(), w.x(),   0;
            return W;
        }

        // Rodrigues
        inline Eigen::Matrix3d so3_exp(const Eigen::Vector3d& w) {
            double th = w.norm();
            if (th < 1e-12) return Eigen::Matrix3d::Identity() + skew(w);
            Eigen::Vector3d a = w / th;
            Eigen::Matrix3d A = skew(a);
            return Eigen::Matrix3d::Identity()
                 + std::sin(th) * A
                 + (1 - std::cos(th)) * (A * A);
        }

        // Left Jacobian of SO(3) and its inverse
        inline Eigen::Matrix3d Jl_so3(const Eigen::Vector3d& w) {
            double th = w.norm();
            if (th < 1e-12) return Eigen::Matrix3d::Identity() + 0.5 * skew(w);
            Eigen::Matrix3d W = skew(w);
            double th2 = th*th;
            double s = std::sin(th), c = std::cos(th);
            return Eigen::Matrix3d::Identity()
                 + (1 - c)/th2 * W
                 + (th - s)/(th2*th) * (W*W);
        }

        inline Eigen::Matrix3d Jl_so3_inv(const Eigen::Vector3d& w) {
        double th = w.norm();
        if (th < 1e-8) {
            // series
            return Eigen::Matrix3d::Identity()
                 - 0.5 * skew(w)
                 + (1.0/12.0) * (skew(w)*skew(w));
        }
        Eigen::Matrix3d W = skew(w);
        double half = 0.5;
        double th2 = th*th;
        double a = 1.0 - (th*std::sin(th))/(2*(1-std::cos(th))); // = 1 - th/(2) * cot(th/2)
        return Eigen::Matrix3d::Identity()
             - half * W
             + a / th2 * (W*W);
        }

        // SE(3) exponential/log with left Jacobian coupling
        inline Eigen::Matrix4d se3_exp(const Eigen::Matrix<double,6,1>& xi) {
            Eigen::Vector3d w = xi.head<3>();
            Eigen::Vector3d v = xi.tail<3>();
            Eigen::Matrix3d R = so3_exp(w);
            Eigen::Matrix3d J = Jl_so3(w);
            Eigen::Vector3d t = J * v;
            Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
            T.topLeftCorner<3,3>() = R;
            T.topRightCorner<3,1>() = t;
            return T;
        }
        inline Eigen::Matrix<double,6,1> se3_log(const Eigen::Matrix4d& T) {
            Eigen::Matrix3d R = T.topLeftCorner<3,3>();
            Eigen::Vector3d t = T.topRightCorner<3,1>();
            Eigen::Vector3d w = so3_log(R);
            Eigen::Matrix3d Jinv = Jl_so3_inv(w);
            Eigen::Vector3d v = Jinv * t;
            Eigen::Matrix<double,6,1> xi;
            xi.head<3>() = w;
            xi.tail<3>() = v;
            return xi;
        }

        inline Eigen::Matrix<double,6,1> residual_se3(const Eigen::Matrix4d& A,
                                                      const Eigen::Matrix4d& B,
                                                      const Eigen::Matrix4d& X){
            // E = (A X)(X B)^(-1) = A X B^{-1} X^{-1}
            Eigen::Matrix4d E = A * X * (B.inverse()) * X.inverse();
            return se3_log(E);
        }

        

        inline Eigen::Matrix<double,6,6> numeric_jacobian(const Eigen::Matrix4d& A,
                                                          const Eigen::Matrix4d& B,
                                                          const Eigen::Matrix4d& X,
                                                          const Eigen::Matrix<double,6,1>& r0){
            Eigen::Matrix<double,6,6> J;

            const double eps_rot   = 1e-6;  // radians
            const double eps_trans = 1e-2;  // millimetres (since your data is in mm)
            for (int k = 0; k < 6; ++k) {
                Eigen::Matrix<double,6,1> d = Eigen::Matrix<double,6,1>::Zero();
                d(k) = (k < 3) ? eps_rot : eps_trans;       // <-- different scales
                Eigen::Matrix4d X_plus = se3_exp(d) * X;      // left perturbation
                Eigen::Matrix<double,6,1> r_plus = residual_se3(A,B,X_plus);
                J.col(k) = (r_plus - r0) / d(k);
            }

            double c3 = J.col(3).norm(), c4 = J.col(4).norm(), c5 = J.col(5).norm();
            // ARMARX_INFO << "J col norms (t): " << c3 << ", " << c4 << ", " << c5;

            return J;
        }

        // helper: summarize residuals for logging
        struct res_stats_t {
            double rot_mean_deg = 0, rot_max_deg = 0;
            double trans_mean = 0, trans_max = 0;
        };

        res_stats_t residual_stats_once(const std::vector<Eigen::Matrix4d>& A_list,
                                               const std::vector<Eigen::Matrix4d>& B_list,
                                               const Eigen::Matrix4d& X);


    private:

        static const std::string defaultName;

        // Robot model / nodes
        std::string robotFile =  "/common/homes/students/ol1584_islam/code/armarx_integration/robots/armar7/models/data/armar7_models/robotmodel/armar7/Armar7.xml";
        std::string baseNodeName = "root";
        std::string neckNodeName = "AzureKinect_Base";  //this is the hand/neck frame 
        std::string rgbNodename = "AzureKinect_RGB";
        std::string calibrationNodeName = "AzureKinect_Calibration"; // this is the eye frame
        VirtualRobot::RobotPtr robot;

        // External components
        visionx::ArMarkerLocalizerInterfacePrx localizer;
        int localizerMarkerID = -1;

        // Task
        armarx::SimpleRunningTask<>::pointer_type task;

        

        // Latest poses
        std::mutex mtx_;
        std::optional<Eigen::Matrix4f> markerInCameraLatest_;
        std::optional<int64_t> markerTsLatestUs_; 

        //  burst-averaging settings
        int  burstSampleCount  = 75; 
        int  burstSleepMillis  = 52;   
        int  burstMaxMillis    = 4000; 
        // debgging timestamps
        std::vector<int64_t> debug_timestamps_;

    
        std::string extrinsic_tranform_json_ = "/common/homes/students/ol1584_islam/code/tutorial/component_tutorials/data/component_tutorials/calibration_data/"; 

        std::vector<Eigen::Matrix4d> A_list_;
        std::vector<Eigen::Matrix4d> B_list_;

        Eigen::Matrix4d X_ = Eigen::Matrix4d::Identity();

        // Gating thresholds
        float gate_max_rot_deg_ = 2.0f;  // degrees
        float gate_max_trans_mm_   = 2.0f;  // mm

        //outlier rejection factor
        float rot_factor = 1.5;
        float trans_factor = 1.5;

        // Dataset buffer
        struct Sample {
            IceUtil::Time timestamp;
            Eigen::Matrix4f A_marker_in_cam; // T_C->M
            Eigen::Matrix4f B_neck_in_base;  // T_B->N
        };
        std::vector<Sample> samples_;

        // Output for data writing and inout for the solver
        std::string outputJsonPath = "/common/homes/students/ol1584_islam/code/tutorial/component_tutorials/data/component_tutorials/calibration_data/handeye_dataset2.json";
        // std::string outputJsonPath1 = "/common/homes/students/ol1584_islam/code/tutorial/component_tutorials/data/component_tutorials/calibration_data/handeye_dataset3.json";
        // std::string outputJsonPath2 = "/common/homes/students/ol1584_islam/code/tutorial/component_tutorials/data/component_tutorials/calibration_data/handeye_dataset4.json";
        // std::string outputJsonPath3 = "/common/homes/students/ol1584_islam/code/tutorial/component_tutorials/data/component_tutorials/calibration_data/handeye_dataset5.json";


        // Remote GUI
        struct Tab : armarx::RemoteGui::Client::Tab {
            armarx::RemoteGui::Client::Button btnAdd;
            armarx::RemoteGui::Client::Button btnDlt;
            armarx::RemoteGui::Client::Button btnSave;
            armarx::RemoteGui::Client::Button btnClear;
            armarx::RemoteGui::Client::Button btnCompute;
            armarx::RemoteGui::Client::Label  lblInfo;
        } tab_;   

        

    };

}  // namespace component_tutorials::components::hand_eye_data_collector
