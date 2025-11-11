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
 * @package    component_tutorials::ArmarXObjects::dummy_localizer
 * @author     ol1584_islam ( ol1584_islam at partner dot kit dot edu )
 * @date       2025
 * @copyright  http://www.gnu.org/licenses/gpl-2.0.txt
 *             GNU General Public License
 */


#include "Component.h"

#include <VirtualRobot/math/Helpers.h>
#include <VirtualRobot/math/Line.h>
#include <VirtualRobot/math/LinearInterpolatedOrientation.h>

#include <RobotAPI/libraries/core/FramedPose.h>


namespace component_tutorials::components::dummy_localizer
{   
        // using namespace armarx;
        // using namespace ::visionx;  

        class MyTrajectory : public math::SimpleAbstractFunctionR1R6
        {
        public:
            MyTrajectory(std::vector<Eigen::Matrix4f> poses, float duration) : duration(duration)
            {
                for (size_t i = 0; i < poses.size(); i++)
                {
                    posFuncts.emplace_back(
                        math::Line::FromPoses(poses.at(i), poses.at((i + 1) % poses.size())));
                    oriFuncts.emplace_back(math::LinearInterpolatedOrientation(
                        math::Helpers::GetOrientation(poses.at(i)),
                        math::Helpers::GetOrientation(poses.at((i + 1) % poses.size())),
                        0,
                        1,
                        true));
                }
            }

            Eigen::Vector3f
            GetPosition(float t) override
            {
                t = fmod(t / duration, 1.0f) * posFuncts.size();
                int i = std::min((int)t, (int)posFuncts.size() - 1);
                float f = t - i;
                return posFuncts.at(i).Get(f);
            }

            Eigen::Quaternionf
            GetOrientation(float t) override
            {
                t = fmod(t / duration, 1.0f) * posFuncts.size();
                int i = std::min((int)t, (int)posFuncts.size() - 1);
                float f = t - i;
                return oriFuncts.at(i).Get(f);
            }

        private:
            std::vector<math::Line> posFuncts;
            std::vector<math::LinearInterpolatedOrientation> oriFuncts;
            float duration;
        };

        // const std::string
        // Component::defaultName = "dummy_localizer";

        armarx::PropertyDefinitionsPtr
        Component::createPropertyDefinitions()
        {
            armarx::PropertyDefinitionsPtr def = new DummyArMarkerLocalizerPropertyDefinitions(getConfigIdentifier());

            return def;
        }


        void
        Component::onInitComponent()
        {
            agentName = getProperty<std::string>("AgentName").getValue();
            frameName = getProperty<std::string>("FrameName").getValue();

            Eigen::Vector3f p1(470, 723, 991);
            Eigen::Vector3f p2(100, 0, 0);
            Eigen::Vector3f p3(100, 0, 100);
            Eigen::Vector3f p4(0, 0, 100);
            float duration = 10.0f;
            std::vector<Eigen::Matrix4f> poses;

            poses.emplace_back(math::Helpers::CreatePose(p1, Eigen::Matrix3f::Identity()));
            poses.emplace_back(math::Helpers::CreatePose(
                p1 + p2,
                Eigen::Matrix3f::Identity() * Eigen::AngleAxisf(-0.25 * M_PI, Eigen::Vector3f::UnitY())));
            poses.emplace_back(math::Helpers::CreatePose(
                p1 + p3,
                Eigen::Matrix3f::Identity() * Eigen::AngleAxisf(-0.5 * M_PI, Eigen::Vector3f::UnitY())));
            poses.emplace_back(math::Helpers::CreatePose(
                p1 + p4,
                Eigen::Matrix3f::Identity() * Eigen::AngleAxisf(-0.75 * M_PI, Eigen::Vector3f::UnitY())));

            trajectory.reset(new MyTrajectory(poses, duration));
        }


        void
        Component::onConnectComponent()
        {
            startTime = armarx::TimeUtil::GetTime();
        }

        void
        Component::onDisconnectComponent()
        {
        }


        void
        Component::onExitComponent()
        {
        }

        // std::string
        // Component::GetDefaultName()
        // {
        //     return Component::defaultName;
        // }

        void
        Component::reportImageAvailable(const std::string&, const Ice::Current&)
        {
            ARMARX_WARNING << "This is not a real image processor. Ignoring any input image!";
        }

        visionx::ArMarkerLocalizationResultList
        Component::LocalizeAllMarkersNow(const Ice::Current&)
        {
            visionx::ArMarkerLocalizationResultList result;
            visionx::ArMarkerLocalizationResult marker;
            marker.id = 1234;

            // 1) Capture time once
            IceUtil::Time now = armarx::TimeUtil::GetTime();  // wall clock (realtime)

            // 2) Build the DTO
            armarx::core::time::dto::DateTime ts;
            ts.timeSinceEpoch.microSeconds = static_cast<long>(now.toMicroSeconds());
            ts.clockType = armarx::core::time::dto::ClockType::Realtime;  // because we used wall-clock time

            marker.timestamp = ts;
            // marker.timestamp = armarx::TimeUtil::GetTime();
            float t = (armarx::TimeUtil::GetTime() - startTime).toSecondsDouble();
            marker.pose = new armarx::FramedPose(
                math::Helpers::CreatePose(trajectory->GetPosition(t), trajectory->GetOrientation(t)),
                frameName,
                agentName);
            result.push_back(marker);
            return result;
        }

        visionx::ArMarkerLocalizationResultList
        Component::GetLatestLocalizationResult(const Ice::Current&)
        {
            return LocalizeAllMarkersNow(Ice::emptyCurrent);
        }


    
    ARMARX_REGISTER_COMPONENT_EXECUTABLE(Component, "DummyArMarkerLocalizer");

} 
     // namespace component_tutorials::components::dummy_localizer
