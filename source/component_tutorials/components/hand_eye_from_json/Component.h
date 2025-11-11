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
 * @package    component_tutorials::ArmarXObjects::hand_eye_from_json
 * @author     ol1584_islam ( ol1584_islam at partner dot kit dot edu )
 * @date       2025
 * @copyright  http://www.gnu.org/licenses/gpl-2.0.txt
 *             GNU General Public License
 */


#pragma once


// #include <mutex>

#include <ArmarXCore/core/Component.h>
#include <Eigen/Dense>
#include <mutex>
#include <string>
#include <vector>

// #include <ArmarXCore/libraries/ArmarXCoreComponentPlugins/DebugObserverComponentPlugin.h>

// #include <ArmarXGui/libraries/ArmarXGuiComponentPlugins/LightweightRemoteGuiComponentPlugin.h>

// #include <RobotAPI/libraries/RobotAPIComponentPlugins/ArVizComponentPlugin.h>

#include <component_tutorials/components/hand_eye_from_json/ComponentInterface.h>


namespace component_tutorials::components::hand_eye_from_json
{

    class Component :
        virtual public armarx::Component,
        virtual public component_tutorials::components::hand_eye_from_json::ComponentInterface
        // , virtual public armarx::DebugObserverComponentPluginUser
        // , virtual public armarx::LightweightRemoteGuiComponentPluginUser
        // , virtual public armarx::ArVizComponentPluginUser
    {
    public:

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


        /* (Requires armarx::LightweightRemoteGuiComponentPluginUser.)
        /// This function should be called once in onConnect() or when you
        /// need to re-create the Remote GUI tab.
        void createRemoteGuiTab();

        /// After calling `RemoteGui_startRunningTask`, this function is
        /// called periodically in a separate thread. If you update variables,
        /// make sure to synchronize access to them.
        void RemoteGui_update() override;
        */


    private:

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

        std::string json_input_path_ = "/common/homes/students/ol1584_islam/handeye_data_synthetic.json";
        std::string json_output_path_ = "/common/homes/students/ol1584_islam"; // optional, can be empty

        // data
        std::vector<Eigen::Matrix4d> A_list_;
        std::vector<Eigen::Matrix4d> B_list_;

        // result
        Eigen::Matrix4d X_ = Eigen::Matrix4d::Identity();

        // mutex if you later call from tasks
        std::mutex mtx_;

        // Private member variables go here.


        /// Properties shown in the Scenario GUI.
        struct Properties
        {
            std::string boxLayerName = "boxes";
            int numBoxes = 10;
        };
        Properties properties;
        /* Use a mutex if you access variables from different threads
         * (e.g. ice functions and RemoteGui_update()).
        std::mutex propertiesMutex;
        */


        /* (Requires the armarx::LightweightRemoteGuiComponentPluginUser.)
        /// Tab shown in the Remote GUI.
        struct RemoteGuiTab : armarx::RemoteGui::Client::Tab
        {
            armarx::RemoteGui::Client::LineEdit boxLayerName;
            armarx::RemoteGui::Client::IntSpinBox numBoxes;

            armarx::RemoteGui::Client::Button drawBoxes;
        };
        RemoteGuiTab tab;
        */

    };

}  // namespace component_tutorials::components::hand_eye_from_json
