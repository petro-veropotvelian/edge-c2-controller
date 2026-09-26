#include "c2_controller.hpp"
#include <sys/types.h>
#include "fc_link.hpp"     // MAVSDK обгортка, API описано у fc_link.hpp
#include "udp_socket.hpp"  // UDP прийом, API описано у udp_socket.hpp

#include <nlohmann/json.hpp>  // Розбiр JSON з точками маршруту вiд auto_stub

#include <cstdlib> // for std::getenv
#include <fstream>
#include <iostream>
#include <string>

static constexpr uint16_t STUB_PORT = 14560;
static constexpr std::size_t BUF_SIZE = 256;

namespace 
{
    const char* to_string(C2State s)
    {
        switch (s)
        {
        case C2State::DISARMED:
            return "DISARMED";
        case C2State::ARMED_HOLD:
            return "ARMED_HOLD";
        case C2State::ARMED_GUIDED:
            return "ARMED_GUIDED";
        case C2State::ARMED_MANUAL:
            return "ARMED_MANUAL";
        };
        return "UNKNOWN";
    }
} // anonymous namespace

struct C2Controller::Impl
{
    C2State state = C2State::DISARMED;
    FcLink    fc;
    UdpSocket stub_socket;
    std::ofstream log_file;
    bool healthy_marked  = false;
    bool have_waypoint   = false;
    float last_north = 0.0f;
    float last_east  = 0.0f;

    bool  dedup_enabled = true;   // by default log filtration (deduplication) is turned on
    bool  have_logged_waypoint = false;
    float logged_north = 0.0f;
    float logged_east  = 0.0f;
    explicit Impl(uint16_t fc_port)
        : fc(fc_port),
        stub_socket(STUB_PORT)
    {
        log_file.open("/var/log/c2/c2.log", std::ios::app);
        if (!log_file.is_open())
        {
            std::cerr << "[C2] warning: cannot open /var/log/c2/c2.log\n";
        }
        if (const char* env = std::getenv("C2_LOG_DEDUP"))
        {
            dedup_enabled = (std::string(env) != "0");
        }
    }

    void transition(C2State next) 
    {
        if (next == state)
        {
            return ;
        }
        log_line(std::string("[C2] state: ") + to_string(state) + " -> " + to_string(next));
        state = next;
        have_logged_waypoint = false;       // reset 
    }

    void log_forward()
    {
        log_line(std::string("[C2] fwd: north=" + std::to_string(last_north) +
                             " east=" + std::to_string(last_east)));
    }

    void log_blocked()
    {
        log_line(std::string("[C2] blocked: waypoint in ")+ to_string(state));
    }
private:
    void log_line(const std::string &line)
    {
        std::cout << line << "\n";
        if (log_file.is_open())
        {
            log_file << line << "\n";
            log_file.flush();
        }
    }
};

C2Controller::C2Controller(uint16_t fc_port)
    : impl_(std::make_unique<Impl>(fc_port))
{
}

C2Controller::~C2Controller() = default;

void C2Controller::tick()
{
    // I. HEALTHCHECK:
    if (!impl_->healthy_marked && impl_->fc.is_connected())
    {
        std::ofstream("/tmp/c2_healthy").close();
        impl_->healthy_marked = true;
    }
    // II. C2State update:
    if (!impl_->fc.is_armed())
    {
        impl_->transition(C2State::DISARMED);
    }
    else
    {
        if (FcLink::FlightMode::Guided == impl_->fc.flight_mode())
        {
            impl_->transition(C2State::ARMED_GUIDED);
        }
        else if (FcLink::FlightMode::Manual == impl_->fc.flight_mode())
        {
            impl_->transition(C2State::ARMED_MANUAL);
        }
        else // FcLink::FlightMode::Hold || FcLink::FlightMode::Unknown
        {
            impl_->transition(C2State::ARMED_HOLD);
        }
    }
    // III. Waypoint reading:
    char buf[BUF_SIZE];
    bool got_new = false;
    ssize_t n=0;
    while ((n = impl_->stub_socket.recv(buf, sizeof(buf)-1)) > 0)
    {
        buf[n] = '\0';
        try
        {
            auto j = nlohmann::json::parse(buf);
            impl_->last_north   = j.at("north_m").get<float>();
            impl_->last_east    = j.at("east_m").get<float>();
            impl_->have_waypoint = true;
            got_new = true;
        }
        catch (const std::exception& e)
        {
            std::cerr << "[C2] warning: bad waypoint json: " << e.what() << "\n";
        }
    }
    // IV. Command forwarding or blocking according to current state:
    /*if (got_new)
    {
        if (impl_->state == C2State::ARMED_GUIDED)
        {
            impl_->fc.go_to_ned(impl_->last_north, impl_->last_east);
            impl_->log_forward();

        }
        else
        {
            impl_->log_blocked();
        }
    }*/
    
    if (got_new && impl_->have_waypoint) 
    {
        bool is_dup = impl_->have_logged_waypoint
                      && impl_->last_north == impl_->logged_north
                      && impl_->last_east  == impl_->logged_east;
        bool should_log = !impl_->dedup_enabled || !is_dup;

        if (impl_->state == C2State::ARMED_GUIDED)
        {
            impl_->fc.go_to_ned(impl_->last_north, impl_->last_east);
            if (should_log)
            {
                impl_->log_forward();
            }
        }
        else if (should_log)
        {
            impl_->log_blocked();
        }

        if (should_log)
        {
            impl_->logged_north = impl_->last_north;
            impl_->logged_east  = impl_->last_east;
            impl_->have_logged_waypoint = true;
        }
    }
}

C2State C2Controller::current_state() const
{
    return impl_->state;
}
