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
 * @package    component_tutorials::ArmarXObjects::random_number_server
 * @author     ol1584_islam ( ol1584_islam at partner dot kit dot edu )
 * @date       2025
 * @copyright  http://www.gnu.org/licenses/gpl-2.0.txt
 *             GNU General Public License
 */


#include "Component.h"

#include <ArmarXCore/libraries/DecoupledSingleComponent/Decoupled.h>

#include <ArmarXCore/core/time/Clock.h>

namespace component_tutorials::components::random_number_server
{

    const std::string
    Component::defaultName = "random_number_server";


    armarx::PropertyDefinitionsPtr
    Component::createPropertyDefinitions()
    {
        armarx::PropertyDefinitionsPtr def = new armarx::ComponentPropertyDefinitions(getConfigIdentifier());

        return def;
    }


    Ice::Int Component::generateRandomNumber(const Ice::Current& )
    {
        ARMARX_INFO << "[Server] Received request.";
        
        std::uniform_int_distribution<int> distribution(1, 10);
        int randomNumber = distribution(this->engine);
        ARMARX_INFO << "[Server] Send response: " << randomNumber;
        
        armarx::Clock::WaitFor(armarx::Duration::Seconds(1));
        return randomNumber;
    }

    void
    Component::onInitComponent()
    {
        std::random_device randomDevice;
        this->engine = std::default_random_engine { randomDevice() };
        // Test the RNG implementation.
        // std::stringstream ss;
        // for (int i = 0; i < 10; ++i)
        // {
        //     ss << "[" << (i + 1) << "] Randomly generated number: " << generateRandomNumber() << "\n";
        // }
        // ARMARX_IMPORTANT << ss.str();

    }


    void
    Component::onConnectComponent()
    {
        
    }


    void
    Component::onDisconnectComponent()
    {
    }


    void
    Component::onExitComponent()
    {
    }


    std::string
    Component::getDefaultName() const
    {
        return Component::defaultName;
    }


    std::string
    Component::GetDefaultName()
    {
        return Component::defaultName;
    }


    ARMARX_REGISTER_COMPONENT_EXECUTABLE(Component, Component::GetDefaultName());

}  // namespace component_tutorials::components::random_number_server