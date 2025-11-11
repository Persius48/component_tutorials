

#include "Component.h"
#include <ArmarXCore/libraries/DecoupledSingleComponent/Decoupled.h>


namespace component_tutorials::components::hello_world
{

    const std::string
    Component::defaultName = "hello_world";


    armarx::PropertyDefinitionsPtr
    Component::createPropertyDefinitions()
    {
        armarx::PropertyDefinitionsPtr def = new armarx::ComponentPropertyDefinitions(getConfigIdentifier());
        return def;
    }


    void
    Component::onInitComponent()
    {
        // std::cout<<"Hello World"<<std::endl;
       ARMARX_INFO << "Hello World";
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

}  // namespace component_tutorials::components::hello_world
