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
        void onLocalizationResult(const Eigen::Matrix4f& markerPoseInCamera);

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
        void load_json();
        void solve_AX_equals_XB();
        void save_result() const;

        // math helpers
        static Eigen::Vector3d rot_log(const Eigen::Matrix3d& R);
        Eigen::Matrix4d to_matrix4d(const std::vector<std::vector<double>>& m) const;
        static void decompose(const Eigen::Matrix4d& T, Eigen::Matrix3d& R, Eigen::Vector3d& t);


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

        // Dataset buffer
        struct Sample {
            IceUtil::Time timestamp;
            Eigen::Matrix4f A_marker_in_cam; // T_C->M
            Eigen::Matrix4f B_neck_in_base;  // T_B->N
        };
        std::vector<Sample> samples_;

        // Output for data writing and inout for the solver
        std::string outputJsonPath = "/common/homes/students/ol1584_islam/code/tutorial/component_tutorials/data/component_tutorials/calibration_data/handeye_dataset.json";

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
