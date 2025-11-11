
#pragma once

#include <ArmarXCore/core/Component.h>

#include <component_tutorials/components/random_number_server/ComponentInterface.h>

#include <random>


namespace component_tutorials::components::random_number_server
{

    class Component :
        virtual public armarx::Component,
        virtual public component_tutorials::components::random_number_server::ComponentInterface
    {
    public:

        /// @see armarx::ManagedIceObject::getDefaultName()
        std::string getDefaultName() const override;

        /// Get the component's default name.
        static std::string GetDefaultName();

        // ComponentInterface interface
        Ice::Int generateRandomNumber(const Ice::Current& current = Ice::emptyCurrent) override;
        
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

        std::default_random_engine engine;

    };

}  // namespace component_tutorials::components::random_number_server
