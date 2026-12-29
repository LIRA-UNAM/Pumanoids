#include "brain.h"
#include "brain_communication.h"

#include <array>
#include <cerrno>
#include <cstring>

BrainCommunication::BrainCommunication(Brain *argBrain) : brain(argBrain) {}

BrainCommunication::~BrainCommunication()
{
    clearupGameControllerUnicast();
    clearupTeamCommunication();
}

void BrainCommunication::initCommunication()
{
    initGameControllerUnicast();
    if (brain->config->enableCom)
    {
        cout << RED_CODE << "Communication enabled." << RESET_CODE << endl;
        _team_udp_port = 10000 + brain->config->teamId;
        initTeamCommunication();
    }
    else
        cout << RED_CODE << "Communication disabled." << RESET_CODE << endl;
}

void BrainCommunication::initGameControllerUnicast()
{
    try
    {
        _gc_send_socket = socket(AF_INET, SOCK_DGRAM, 0);
        if (_gc_send_socket < 0)
            throw std::runtime_error(format("gc socket failed: %s", strerror(errno)));

        string gamecontrol_ip = brain->get_parameter("game_control_ip").as_string();
        cout << GREEN_CODE << format("GameControl IP: %s", gamecontrol_ip.c_str())
             << RESET_CODE << endl;
        _gcsaddr.sin_family = AF_INET;
        _gcsaddr.sin_addr.s_addr = inet_addr(gamecontrol_ip.c_str());
        _gcsaddr.sin_port = htons(GAMECONTROLLER_RETURN_PORT);

        _unicast_gamecontrol_flag.store(true);
        _gamecontrol_unicast_thread = std::thread([this](){ unicastToGameController(); });
    }
    catch(const std::exception& e)
    {
        std::cerr << e.what() << '\n';
    }
}

void BrainCommunication::clearupGameControllerUnicast()
{
    _unicast_gamecontrol_flag.store(false);
    if (_gamecontrol_unicast_thread.joinable())
        _gamecontrol_unicast_thread.join();
    if (_gc_send_socket >= 0)
    {
        close(_gc_send_socket);
        _gc_send_socket = -1;
    }
}

void BrainCommunication::unicastToGameController()
{
    while (_unicast_gamecontrol_flag.load())
    {
        // Protocol is unknown until the GameController receiver accepts a packet.
        // This prevents a startup v12/v2 response from being emitted to a v20 referee.
        const uint16_t protocolVersion = _game_controller_protocol_version.load();
        if (protocolVersion == 0)
        {
            this_thread::sleep_for(chrono::milliseconds(GAME_CONTROLLER_PROTOCOL_WAIT_INTERVAL_MS));
            continue;
        }

        if (protocolVersion >= 20)
        {
            const bool ballLocationKnown = brain->tree->getEntry<bool>("ball_location_known");
            gc_return_data_v20.teamNum = brain->config->teamId;
            gc_return_data_v20.playerNum = brain->config->playerId;
            gc_return_data_v20.fallen =
                brain->data->recoveryState == RobotRecoveryState::HAS_FALLEN ? 1 : 0;
            gc_return_data_v20.pose[0] = static_cast<float>(brain->data->robotPoseToField.x * 1000.0);
            gc_return_data_v20.pose[1] = static_cast<float>(brain->data->robotPoseToField.y * 1000.0);
            gc_return_data_v20.pose[2] = static_cast<float>(brain->data->robotPoseToField.theta);
            gc_return_data_v20.ballAge = ballLocationKnown
                ? static_cast<float>(brain->msecsSince(brain->data->ball.timePoint) / 1000.0)
                : -1.0F;
            gc_return_data_v20.ball[0] = ballLocationKnown
                ? static_cast<float>(brain->data->ball.posToRobot.x * 1000.0)
                : 0.0F;
            gc_return_data_v20.ball[1] = ballLocationKnown
                ? static_cast<float>(brain->data->ball.posToRobot.y * 1000.0)
                : 0.0F;
            const int ret = sendto(_gc_send_socket, &gc_return_data_v20,
                                   sizeof(gc_return_data_v20), 0,
                                   reinterpret_cast<sockaddr *>(&_gcsaddr), sizeof(_gcsaddr));
            if (ret < 0)
                cout << RED_CODE << format("gc sendto failed: %s", strerror(errno)) << RESET_CODE << endl;
        }
        else
        {
            gc_return_data.team = brain->config->teamId;
            gc_return_data.player = brain->config->playerId;
            gc_return_data.message = GAMECONTROLLER_RETURN_MSG_ALIVE;
            const int ret = sendto(_gc_send_socket, &gc_return_data, sizeof(gc_return_data), 0,
                                   reinterpret_cast<sockaddr *>(&_gcsaddr), sizeof(_gcsaddr));
            if (ret < 0)
                cout << RED_CODE << format("gc sendto failed: %s", strerror(errno)) << RESET_CODE << endl;
        }
        this_thread::sleep_for(chrono::milliseconds(BROADCAST_GAME_CONTROL_INTERVAL_MS));
    }
}

void BrainCommunication::initTeamCommunication()
{
    try
    {
        _team_socket = socket(AF_INET, SOCK_DGRAM, 0);
        if (_team_socket < 0)
            throw std::runtime_error(format("socket failed: %s", strerror(errno)));

        int reuse = 1;
        if (setsockopt(_team_socket, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0)
            throw std::runtime_error(format("Failed to set SO_REUSEADDR: %s", strerror(errno)));
#ifdef SO_REUSEPORT
        // Permite múltiples procesos brain del mismo equipo escuchando el mismo puerto UDP en un solo host.
        if (setsockopt(_team_socket, SOL_SOCKET, SO_REUSEPORT, &reuse, sizeof(reuse)) < 0)
            throw std::runtime_error(format("Failed to set SO_REUSEPORT: %s", strerror(errno)));
#endif
        int broadcast = 1;
        if (setsockopt(_team_socket, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast)) < 0)
            throw std::runtime_error(format("Failed to set SO_BROADCAST: %s", strerror(errno)));
        timeval receiveTimeout{};
        receiveTimeout.tv_usec = 200000;
        if (setsockopt(_team_socket, SOL_SOCKET, SO_RCVTIMEO,
                       &receiveTimeout, sizeof(receiveTimeout)) < 0)
            throw std::runtime_error(format("Failed to set SO_RCVTIMEO: %s", strerror(errno)));

        sockaddr_in receiveAddr{};
        receiveAddr.sin_family = AF_INET;
        receiveAddr.sin_addr.s_addr = htonl(INADDR_ANY);
        receiveAddr.sin_port = htons(_team_udp_port);
        if (bind(_team_socket, reinterpret_cast<sockaddr *>(&receiveAddr), sizeof(receiveAddr)) < 0)
            throw std::runtime_error(format("bind failed: %s (port=%d)", strerror(errno), _team_udp_port));

        _team_broadcast_addr.sin_family = AF_INET;
        _team_broadcast_addr.sin_addr.s_addr = INADDR_BROADCAST;
        _team_broadcast_addr.sin_port = htons(_team_udp_port);
        cout << GREEN_CODE << format("Team communication broadcast/listen on UDP port %d", _team_udp_port)
             << RESET_CODE << endl;

        _team_communication_flag.store(true);
        _team_broadcast_thread = std::thread([this](){ broadcastTeamCommunication(); });
        _team_receive_thread = std::thread([this](){ spinTeamCommunicationReceiver(); });
    }
    catch(const std::exception& e)
    {
        _team_communication_flag.store(false);
        if (_team_broadcast_thread.joinable())
            _team_broadcast_thread.join();
        if (_team_receive_thread.joinable())
            _team_receive_thread.join();
        std::cerr << e.what() << '\n';
#ifdef BRAIN_ENABLE_RERUN
        brain->log->log("error/communication",
                        rerun::TextLog(format("Failed to initialize team communication: %s", e.what())));
#endif
        if (_team_socket >= 0)
        {
            close(_team_socket);
            _team_socket = -1;
        }
    }
}

void BrainCommunication::broadcastTeamCommunication()
{
#ifdef BRAIN_ENABLE_RERUN
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/sendMsg", rerun::TextLog(msg));
    };
#else
    auto log = [=](string) {};
#endif
    while (_team_communication_flag.load())
    {
        TeamCommunicationMsg msg{};
        const bool ballLocationKnown = brain->tree->getEntry<bool>("ball_location_known");
        msg.validation = VALIDATION_COMMUNICATION;
        msg.communicationId = _team_communication_msg_id++;
        msg.teamId = brain->config->teamId;
        msg.playerId = brain->config->playerId;
        msg.playerRole = brain->tree->getEntry<string>("player_role") == "striker" ? 1 : 2;
        msg.isAlive = brain->data->tmImAlive;
        msg.isLead = brain->data->tmImLead;
        msg.isInVisualKick = brain->data->tmImInVisualKick;
        msg.ballDetected = ballLocationKnown && brain->data->ballDetected;
        msg.ballLocationKnown = ballLocationKnown;
        msg.ballConfidence = ballLocationKnown ? brain->data->ball.confidence : 0.0;
        msg.ballRange = ballLocationKnown ? brain->data->ball.range : 0.0;
        msg.cost = brain->data->tmMyCost;
        msg.ballPosToField = ballLocationKnown ? brain->data->ball.posToField : Point{};
        msg.robotPoseToField = brain->data->robotPoseToField;
        msg.kickDir = brain->data->kickDir;
        msg.thetaRb = ballLocationKnown ? brain->data->robotBallAngleToField : 0.0;
        msg.cmdId = brain->data->tmMyCmdId;
        msg.cmd = brain->data->tmMyCmd;
        {
            std::lock_guard<std::mutex> cooperationLock(brain->data->cooperationMutex);
            if (brain->data->openPlayPass.lastPasserId > 0)
            {
                const double elapsedMs =
                    brain->monotonicElapsedMs(brain->data->openPlayPass.lastPassReceivedAt);
                if (std::isfinite(elapsedMs) && elapsedMs >= 0.0 && elapsedMs <= 10000.0)
                {
                    msg.lastPasserId = brain->data->openPlayPass.lastPasserId;
                    msg.passChainCount = brain->data->openPlayPass.passChainCount;
                }
            }
            if (brain->data->openPlayPass.active &&
                brain->data->openPlayPass.receiverId > 0 &&
                brain->data->tmImLead)
            {
                msg.passReceiverId = brain->data->openPlayPass.receiverId;
                msg.passTargetX = brain->data->openPlayPass.target.x;
                msg.passTargetY = brain->data->openPlayPass.target.y;
            }
        }
        log(format("ImAlive: %d, ImLead: %d, myCost: %.1f, myCmdId: %d, myCmd: %d",
                    msg.isAlive, msg.isLead, msg.cost, msg.cmdId, msg.cmd));

        int ret = sendto(_team_socket, &msg, sizeof(msg), 0,
                         reinterpret_cast<sockaddr *>(&_team_broadcast_addr),
                         sizeof(_team_broadcast_addr));
        if (ret < 0 && (errno == ENETUNREACH || errno == ENETDOWN) &&
            _team_broadcast_addr.sin_addr.s_addr == htonl(INADDR_BROADCAST) &&
            brain->get_parameter("use_sim_time").as_bool())
        {
            // Sin interfaz externa activa en simulación: usar broadcast de loopback (127.255.255.255).
            _team_broadcast_addr.sin_addr.s_addr = htonl(0x7FFFFFFF);
            ret = sendto(_team_socket, &msg, sizeof(msg), 0,
                         reinterpret_cast<sockaddr *>(&_team_broadcast_addr),
                         sizeof(_team_broadcast_addr));
        }
        if (ret < 0)
            cout << RED_CODE << format("team broadcast failed: %s", strerror(errno)) << RESET_CODE << endl;
        else
        {
            std::lock_guard<std::mutex> lock(brain->data->tmCommMutex);
            brain->data->sendId = msg.communicationId;
            brain->data->sendTime = brain->monotonicNow();
        }
        this_thread::sleep_for(chrono::milliseconds(TEAM_COMMUNICATION_INTERVAL_MS));
    }
}

void BrainCommunication::spinTeamCommunicationReceiver()
{
#ifdef BRAIN_ENABLE_RERUN
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/receiveMsg", rerun::TextLog(msg));
    };
#else
    auto log = [=](string) {};
#endif
    sockaddr_in addr{};
    socklen_t addrLen = sizeof(addr);
    TeamCommunicationMsg msg{};
    std::array<unsigned char, 256> packet{};

    while (_team_communication_flag.load())
    {
        msg = TeamCommunicationMsg{};
        packet.fill(0);
        addrLen = sizeof(addr);
        const ssize_t len = recvfrom(_team_socket, packet.data(), packet.size(), 0,
                                     reinterpret_cast<sockaddr *>(&addr), &addrLen);
        if (len < 0)
        {
            if (!_team_communication_flag.load())
                break;
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
                continue;
            cout << RED_CODE << format("receiving UDP message failed: %s", strerror(errno))
                 << RESET_CODE << endl;
            continue;
        }
        if (len != static_cast<ssize_t>(TEAM_COMMUNICATION_LEGACY_SIZE) &&
            len != static_cast<ssize_t>(sizeof(TeamCommunicationMsg)) &&
            len != static_cast<ssize_t>(sizeof(TeamCommunicationMsgV3)) &&
            len != static_cast<ssize_t>(sizeof(TeamCommunicationMsgV2)) &&
            len != static_cast<ssize_t>(sizeof(TeamCommunicationMsgInsertedV1)))
            continue;

        int validation = 0;
        std::memcpy(&validation, packet.data(), sizeof(validation));
        if (len == static_cast<ssize_t>(TEAM_COMMUNICATION_LEGACY_SIZE) &&
            validation == VALIDATION_COMMUNICATION_LEGACY)
        {
            TeamCommunicationMsgLegacy legacy{};
            std::memcpy(&legacy, packet.data(), sizeof(legacy));
            msg.validation = VALIDATION_COMMUNICATION;
            msg.communicationId = legacy.communicationId;
            msg.teamId = legacy.teamId;
            msg.playerId = legacy.playerId;
            msg.playerRole = legacy.playerRole;
            msg.isAlive = legacy.isAlive;
            msg.isLead = legacy.isLead;
            msg.ballDetected = legacy.ballDetected;
            msg.ballLocationKnown = legacy.ballLocationKnown;
            msg.ballConfidence = legacy.ballConfidence;
            msg.ballRange = legacy.ballRange;
            msg.cost = legacy.cost;
            msg.ballPosToField = legacy.ballPosToField;
            msg.robotPoseToField = legacy.robotPoseToField;
            msg.kickDir = legacy.kickDir;
            msg.thetaRb = legacy.thetaRb;
            msg.cmdId = legacy.cmdId;
            msg.cmd = legacy.cmd;
            msg.isInVisualKick = false;
        }
        else if (len == static_cast<ssize_t>(sizeof(TeamCommunicationMsg)) &&
                 validation == VALIDATION_COMMUNICATION)
            std::memcpy(&msg, packet.data(), sizeof(msg));
        else if (len == static_cast<ssize_t>(sizeof(TeamCommunicationMsgV3)) &&
                 validation == VALIDATION_COMMUNICATION)
        {
            TeamCommunicationMsgV3 v3{};
            std::memcpy(&v3, packet.data(), sizeof(v3));
            std::memcpy(&msg, &v3, sizeof(v3));
            msg.lastPasserId = 0;
            msg.passChainCount = 0;
        }
        else if (len == static_cast<ssize_t>(sizeof(TeamCommunicationMsgV2)) &&
                 validation == VALIDATION_COMMUNICATION)
        {
            TeamCommunicationMsgV2 v2{};
            std::memcpy(&v2, packet.data(), sizeof(v2));
            msg.validation = VALIDATION_COMMUNICATION;
            msg.communicationId = v2.communicationId;
            msg.teamId = v2.teamId;
            msg.playerId = v2.playerId;
            msg.playerRole = v2.playerRole;
            msg.isAlive = v2.isAlive;
            msg.isLead = v2.isLead;
            msg.ballDetected = v2.ballDetected;
            msg.ballLocationKnown = v2.ballLocationKnown;
            msg.ballConfidence = v2.ballConfidence;
            msg.ballRange = v2.ballRange;
            msg.cost = v2.cost;
            msg.ballPosToField = v2.ballPosToField;
            msg.robotPoseToField = v2.robotPoseToField;
            msg.kickDir = v2.kickDir;
            msg.thetaRb = v2.thetaRb;
            msg.cmdId = v2.cmdId;
            msg.cmd = v2.cmd;
            msg.isInVisualKick = v2.isInVisualKick;
            msg.passReceiverId = 0;
            msg.passTargetX = 0.0;
            msg.passTargetY = 0.0;
        }
        else if (len == static_cast<ssize_t>(sizeof(TeamCommunicationMsgInsertedV1)) &&
                 validation == VALIDATION_COMMUNICATION_LEGACY)
        {
            TeamCommunicationMsgInsertedV1 inserted{};
            std::memcpy(&inserted, packet.data(), sizeof(inserted));
            msg.validation = VALIDATION_COMMUNICATION;
            msg.communicationId = inserted.communicationId;
            msg.teamId = inserted.teamId;
            msg.playerId = inserted.playerId;
            msg.playerRole = inserted.playerRole;
            msg.isAlive = inserted.isAlive;
            msg.isLead = inserted.isLead;
            msg.ballDetected = inserted.ballDetected;
            msg.ballLocationKnown = inserted.ballLocationKnown;
            msg.ballConfidence = inserted.ballConfidence;
            msg.ballRange = inserted.ballRange;
            msg.cost = inserted.cost;
            msg.ballPosToField = inserted.ballPosToField;
            msg.robotPoseToField = inserted.robotPoseToField;
            msg.kickDir = inserted.kickDir;
            msg.thetaRb = inserted.thetaRb;
            msg.cmdId = inserted.cmdId;
            msg.cmd = inserted.cmd;
            msg.isInVisualKick = inserted.isInVisualKick;
        }
        else
            continue;

        if (msg.teamId != brain->config->teamId)
            continue;
        const auto rxNow = brain->monotonicNow();
        {
            std::lock_guard<std::mutex> lock(brain->data->tmCommMutex);
            brain->data->tmIP = inet_ntoa(addr.sin_addr);
            if (msg.playerId == brain->config->playerId)
            {
                brain->data->sendId = msg.communicationId;
                brain->data->sendTime = rxNow;
                continue;
            }
        }

        const int tmIdx = msg.playerId - 1;
        if (tmIdx < 0 || tmIdx >= HL_MAX_NUM_PLAYERS || brain->data->penalty[tmIdx] == SUBSTITUTE)
            continue;
        log(format("TMID: %d, alive: %d, lead: %d, cost: %.1f, CmdId: %d, Cmd: %d",
                    msg.playerId, msg.isAlive, msg.isLead, msg.cost, msg.cmdId, msg.cmd));
        {
            std::lock_guard<std::mutex> lock(brain->data->tmCommMutex);
            TMStatus &tmStatus = brain->data->tmStatus[tmIdx];
            const Pose2D prevPose = tmStatus.robotPoseToField;
            const rclcpp::Time prevTime = tmStatus.timeLastCom;
            const bool hadSample = tmStatus.hasRobotPoseSample;
            tmStatus.role = msg.playerRole == 1 ? "striker" : "goal_keeper";
            tmStatus.isAlive = msg.isAlive;
            tmStatus.ballDetected = msg.ballDetected;
            tmStatus.ballLocationKnown = msg.ballLocationKnown;
            tmStatus.ballConfidence = msg.ballConfidence;
            tmStatus.ballRange = msg.ballRange;
            tmStatus.cost = msg.cost;
            tmStatus.isLead = msg.isLead;
            tmStatus.isInVisualKick = msg.isInVisualKick;
            tmStatus.ballPosToField = msg.ballPosToField;
            tmStatus.robotPoseToField = msg.robotPoseToField;
            if (hadSample && prevTime.nanoseconds() > 0 &&
                prevTime.get_clock_type() == rxNow.get_clock_type())
            {
                const double dtSec = (rxNow - prevTime).seconds();
                if (dtSec >= 0.02 && dtSec <= 1.5 &&
                    std::isfinite(prevPose.x) && std::isfinite(prevPose.y) &&
                    std::isfinite(msg.robotPoseToField.x) && std::isfinite(msg.robotPoseToField.y))
                {
                    const double rawVx = std::clamp((msg.robotPoseToField.x - prevPose.x) / dtSec, -2.0, 2.0);
                    const double rawVy = std::clamp((msg.robotPoseToField.y - prevPose.y) / dtSec, -2.0, 2.0);
                    constexpr double kAlpha = 0.35;
                    tmStatus.robotVelXToField = kAlpha * rawVx + (1.0 - kAlpha) * tmStatus.robotVelXToField;
                    tmStatus.robotVelYToField = kAlpha * rawVy + (1.0 - kAlpha) * tmStatus.robotVelYToField;
                }
                else if (dtSec > 1.5)
                {
                    tmStatus.robotVelXToField = 0.0;
                    tmStatus.robotVelYToField = 0.0;
                }
            }
            tmStatus.hasRobotPoseSample = true;
            tmStatus.kickDir = msg.kickDir;
            tmStatus.thetaRb = msg.thetaRb;
            tmStatus.timeLastCom = rxNow;
            if (msg.ballDetected)
            {
                tmStatus.timeLastDirectBallObs = rxNow;
            }
            tmStatus.cmd = msg.cmd;
            tmStatus.cmdId = msg.cmdId;
            tmStatus.passReceiverId = msg.passReceiverId;
            tmStatus.passTargetX = msg.passTargetX;
            tmStatus.passTargetY = msg.passTargetY;
            tmStatus.lastPasserId = msg.lastPasserId;
            tmStatus.passChainCount = msg.passChainCount;
            if (msg.isAlive && msg.isLead && msg.passReceiverId == brain->config->playerId)
            {
                brain->data->openPlayPass.lastPasserId = msg.playerId;
                brain->data->openPlayPass.passChainCount = std::min(msg.passChainCount + 1, 10);
                brain->data->openPlayPass.lastPassReceivedAt = brain->monotonicNow();
            }
            if (msg.cmdId > brain->data->tmCmdId)
            {
                brain->data->tmCmdId = msg.cmdId;
                brain->data->tmReceivedCmd = msg.cmd;
                brain->data->tmLastCmdChangeTime = rxNow;
                log(format("Received new command from teammate %d: %d", msg.playerId, msg.cmd));
            }
        }
    }
}

void BrainCommunication::clearupTeamCommunication()
{
    _team_communication_flag.store(false);
    if (_team_broadcast_thread.joinable())
        _team_broadcast_thread.join();
    if (_team_receive_thread.joinable())
        _team_receive_thread.join();
    if (_team_socket >= 0)
    {
        close(_team_socket);
        _team_socket = -1;
    }
}
