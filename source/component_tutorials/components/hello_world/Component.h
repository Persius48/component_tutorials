#pragma once

#include <ArmarXCore/core/Component.h>
#include <component_tutorials/components/hello_world/ComponentInterface.h>


namespace component_tutorials::components::hello_world
{

    class Component :
        virtual public armarx::Component,
        virtual public component_tutorials::components::hello_world::ComponentInterface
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


    private:

        static const std::string defaultName;

    };

}  // namespace component_tutorials::components::hello_world
