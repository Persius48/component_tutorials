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


#pragma once


#include <mutex>

#include <VirtualRobot/math/AbstractFunctionR1R6.h>
#include <VirtualRobot/math/MathForwardDefinitions.h>

#include <ArmarXCore/core/Component.h>
#include <ArmarXCore/core/time/TimeUtil.h>

#include <VisionX/interface/components/ArMarkerLocalizerInterface.h>
#include <ArmarXCore/libraries/DecoupledSingleComponent/Decoupled.h>


namespace component_tutorials::components::dummy_localizer
{   

    class DummyArMarkerLocalizerPropertyDefinitions : public armarx::ComponentPropertyDefinitions
    {
    public:
        DummyArMarkerLocalizerPropertyDefinitions(std::string prefix) :
            armarx::ComponentPropertyDefinitions(prefix)
        {
            //defineRequiredProperty<std::string>("PropertyName", "Description");
            //defineOptionalProperty<std::string>("PropertyName", "DefaultValue", "Description");
            defineOptionalProperty<std::string>("AgentName", "Armar6", "Agent name");
            defineOptionalProperty<std::string>("FrameName", "root", "Frame name");
        }
    };

    class Component :
        virtual public armarx::Component,
        virtual public visionx::ArMarkerLocalizerInterface
        // , virtual public armarx::DebugObserverComponentPluginUser
        // , virtual public armarx::LightweightRemoteGuiComponentPluginUser
        // , virtual public armarx::ArVizComponentPluginUser
    {
    public:

        /// @see armarx::ManagedIceObject::getDefaultName()
        std::string
        getDefaultName() const override
        {
            return "AzureKinectArMarkerLocalizerOpenCV";
        }

        /// Get the component's default name.
        // static std::string GetDefaultName();

    // private:
        // static const std::string defaultName;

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


        std::string frameName;
        std::string agentName;
        math::SimpleAbstractFunctionR1R6Ptr trajectory;
        IceUtil::Time startTime;


        public:
        void reportImageAvailable(const std::string&, const Ice::Current&) override;
        visionx::ArMarkerLocalizationResultList LocalizeAllMarkersNow(const Ice::Current&) override;
        visionx::ArMarkerLocalizationResultList GetLatestLocalizationResult(const Ice::Current&) override;

    };

}  // namespace component_tutorials::components::dummy_localizer
