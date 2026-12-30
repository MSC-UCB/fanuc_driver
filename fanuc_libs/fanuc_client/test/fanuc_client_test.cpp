// SPDX-FileCopyrightText: 2025-2026, FANUC America Corporation
// SPDX-FileCopyrightText: 2025-2026, FANUC CORPORATION
//
// SPDX-License-Identifier: Apache-2.0

#include <arpa/inet.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "fanuc_client/fanuc_client.hpp"

class MockStreamMotionConnection : public stream_motion::StreamMotionInterface
{
public:
  explicit MockStreamMotionConnection(std::atomic<bool>& stream_connected) : stream_connected_{ stream_connected }
  {
    status_.status = 15;
    status_.joint_angle = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
  }

  bool streamConnected() const
  {
    return stream_connected_;
  }

  void sendStartPacket() override
  {
    stream_connected_ = true;
  }

  void sendStopPacket() const override
  {
    stream_connected_ = false;
  }

  MOCK_METHOD(void, clearRecvBuffer, (), (override));

  void sendCommand(const std::array<double, stream_motion::kMaxAxisNumber>& command_pos, bool is_last_command,
                   const std::array<uint8_t, 256>& io_command, const uint8_t do_motn_ctrl) const override
  {
    for (int i = 0; i < stream_motion::kMaxAxisNumber; ++i)
    {
      status_.joint_angle[i] = static_cast<float>(command_pos[i]);
    }
  }

  bool getStatusPacket(stream_motion::RobotStatusPacket& status) override
  {
    if (!stream_connected_)
    {
      return false;
    }
    status = status_;
    return true;
  }

  bool getRobotLimits(const uint32_t axis_number, stream_motion::RobotThresholdPacket& robot_threshold_velocity,
                      stream_motion::RobotThresholdPacket& robot_threshold_acceleration,
                      stream_motion::RobotThresholdPacket& robot_threshold_jerk) const override
  {
    robot_threshold_velocity.axis_number = axis_number;
    robot_threshold_acceleration.axis_number = axis_number;
    robot_threshold_jerk.axis_number = axis_number;
    for (int i = 0; i < 20; ++i)
    {
      robot_threshold_velocity.full_payload[i] = 200.0f;
      robot_threshold_velocity.no_payload[i] = 200.0f;
      robot_threshold_acceleration.full_payload[i] = 2000.0f;
      robot_threshold_acceleration.no_payload[i] = 2000.0f;
      robot_threshold_jerk.full_payload[i] = 20000.0f;
      robot_threshold_jerk.no_payload[i] = 20000.0f;
    }
    return true;
  }

  bool configureGPIO(const stream_motion::GPIOConfiguration& config) const override
  {
    return true;
  }

  bool getControllerCapability(stream_motion::ControllerCapabilityResultPacket& controller_capability) override
  {
    controller_capability.sampling_rate = 8;
    return true;
  }

  void configureForceSensor(uint32_t do_reset, uint32_t force_sensor_type) const override
  {
  }

private:
  mutable stream_motion::RobotStatusPacket status_;
  std::atomic<bool>& stream_connected_;
};

class MockRMIConnection : public rmi::RMIConnectionInterface
{
public:
  ~MockRMIConnection() override = default;

  MOCK_METHOD(rmi::ConnectROS2Packet::Response, connect, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::DisconnectPacket::Response, disconnect, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::InitializePacket::Response, initializeRemoteMotion, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::InitializePacket::Response, initializeRemoteMotion,
              (std::optional<double> timeout, const std::optional<uint8_t> groupmask,
               const std::optional<std::string>& rtsa, const std::optional<std::string>& pltzmode),
              (override));
  MOCK_METHOD(rmi::ProgramCallPacket::Response, programCall,
              (const std::string& program_name, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ProgramCallPacket::Response, programCall,
              (const std::string& program_name, std::optional<double> timeout,
               const std::vector<rmi::RMICallParam>& params),
              (override));
  MOCK_METHOD(rmi::ProgramCallPacket::Request, programCallNonBlocking, (const std::string& program_name), (override));
  MOCK_METHOD(rmi::ProgramCallPacket::Request, programCallNonBlocking,
              (const std::string& program_name, const std::vector<rmi::RMICallParam>& params), (override));
  MOCK_METHOD(rmi::StatusRequestPacket::Response, getStatus, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::SetSpeedOverridePacket::Response, setSpeedOverride, (int value, std::optional<double> timeout),
              (override));
  MOCK_METHOD(rmi::AbortPacket::Response, abort, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::PausePacket::Response, pause, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ContinuePacket::Response, resume, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ResetRobotPacket::Response, reset, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ReadErrorPacket::Response, readError, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ReadErrorPacket::Response, readError,
              (std::optional<double> timeout, const std::optional<uint8_t> count), (override));
  MOCK_METHOD(rmi::GetUFrameToolFramePacket::Response, getUFrameUTool,
              (std::optional<double> timeout, const std::optional<uint8_t> group), (override));
  MOCK_METHOD(rmi::SetUFrameToolFramePacket::Response, setUFrameUTool,
              (const int uframe, const int utool, std::optional<double> timeout, const std::optional<uint8_t> group),
              (override));
  MOCK_METHOD(rmi::ReadUFrameDataPacket::Response, readUFrameData,
              (const int uframe, std::optional<double> timeout, const std::optional<uint8_t> group), (override));
  MOCK_METHOD(rmi::WriteUFrameDataPacket::Response, writeUFrameData,
              (const int uframe, const rmi::FrameData data, std::optional<double> timeout,
               const std::optional<uint8_t> group),
              (override));
  MOCK_METHOD(rmi::ReadUToolDataPacket::Response, readUToolData,
              (const int utool, std::optional<double> timeout, const std::optional<uint8_t> group), (override));
  MOCK_METHOD(rmi::WriteUToolDataPacket::Response, writeUToolData,
              (const int utool, const rmi::FrameData data, std::optional<double> timeout,
               const std::optional<uint8_t> group),
              (override));
  MOCK_METHOD(rmi::WritePositionRegisterPacket::Response, writePositionRegister,
              (int register_number, const std::string& representation, const rmi::ConfigurationData& configuration,
               const rmi::PositionData& position, const rmi::JointAngleData& joint_angle, std::optional<double> timeout),
              (override));
  MOCK_METHOD(rmi::ReadPositionRegisterPacket::Response, readPositionRegister,
              (int register_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ReadNumericRegisterPacket::Response, readNumericRegister,
              (int register_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::WriteNumericRegisterPacket::Response, writeNumericRegister,
              (int register_number, (std::variant<int, float>)value, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ReadDigitalInputPortPacket::Response, readDigitalInputPort,
              (uint16_t port_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::WriteDigitalOutputPacket::Response, writeDigitalOutputPort,
              (uint16_t port_number, bool port_value, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::ReadIOPortPacket::Response, readIOPort,
              (const std::string& port_type, int port_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::WriteIOPortPacket::Response, writeIOPort,
              (int port_number, const std::string& port_type, (std::variant<int, float>)port_value,
               std::optional<double> timeout),
              (override));
  rmi::ReadVariablePacket::Response readVariablePacket(const std::string& variable_name,
                                                       std::optional<double> timeout) override
  {
    assert(variable_name == std::string("$STMO.$COM_INT"));
    rmi::ReadVariablePacket::Response response{};
    response.VariableValue = 8;
    return response;
  }
  MOCK_METHOD(rmi::WriteVariablePacket::Response, writeVariablePacket,
              (const std::string& variable_name, (std::variant<int, float>)value, std::optional<double> timeout),
              (override));
  MOCK_METHOD(rmi::GetExtendedStatusPacket::Response, getExtendedStatus, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::SetPayloadPacket::Response, setPayloadSchedule,
              (uint8_t payload_schedule_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::SetPayloadValuePacket::Response, setPayloadValue,
              (uint8_t payload_schedule_number, float mass, float cg_x, float cg_y, float cg_z, bool use_in, float in_x,
               float in_y, float in_z, std::optional<double> timeout),
              (override));
  MOCK_METHOD(rmi::SetPayloadCompPacket::Response, setPayloadComp,
              (uint8_t payload_schedule_number, float mass, float cg_x, float cg_y, float cg_z, float in_x, float in_y,
               float in_z, std::optional<double> timeout),
              (override));
  MOCK_METHOD(rmi::GetPayloadPacket::Response, getPayloadSchedule, (std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::GetPayloadValuePacket::Response, getPayloadValue,
              (uint16_t payload_schedule_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::GetPayloadCompPacket::Response, getPayloadComp,
              (uint16_t payload_schedule_number, std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::JointMotionJRepPacket::Response, sendJointMotion,
              (rmi::JointMotionJRepPacket::Request joint_motion_request, const std::optional<double> timeout),
              (override));
  MOCK_METHOD(rmi::ReadJointAnglesPacket::Response, readJointAngles,
              (const std::optional<uint8_t>& group, const std::optional<double> timeout), (override));
  MOCK_METHOD(rmi::GetCartesianPositionPacket::Response, getCartesianPosition,
              (std::optional<double> timeout, const std::optional<uint8_t> group), (override));
  MOCK_METHOD(rmi::GetTCPSpeedPacket::Response, getTCPSpeed,
              (std::optional<double> timeout, const std::optional<uint8_t> group), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::JointMotionPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::JointMotionJRepPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::JointRelativePacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::JointRelativeJRepPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::LinearMotionPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::LinearMotionJRepPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::LinearRelativePacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::LinearRelativeJRepPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::CircularMotionPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::CircularRelativePacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::SplineMotionPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::SplineMotionJRepPacket::Request & packet), (override));

  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::WaitForDINPacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::SetUFramePacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::SetToolFramePacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::WaitForTimePacket::Request & packet), (override));
  MOCK_METHOD(void, sendRMIPacketNonBlocking, (rmi::SetPayloadInstructionPacket::Request & packet), (override));

  MOCK_METHOD(std::string, getErrorMessageString, (const uint32_t error_code), (override));

  MOCK_METHOD(int32_t, getRemainingBuffuerSize, (), (override));
  MOCK_METHOD(void, setEncoding, (const std::string& encoding), (override));

  MOCK_METHOD(std::optional<rmi::SystemFaultPacket>, checkSystemFault, (), (override));
  MOCK_METHOD(std::optional<rmi::TimeoutTerminatePacket>, checkTimeoutTerminate, (), (override));
  MOCK_METHOD(std::optional<rmi::CommunicationPacket>, checkCommunicationPacket, (), (override));
  MOCK_METHOD(std::optional<rmi::UnknownPacket>, checkUnknownPacket, (), (override));
  MOCK_METHOD(std::optional<rmi::InstructionResponse>, getLastInstructionResponse, (), (override));
};

using NiceMockStreamMotionConnection = testing::NiceMock<MockStreamMotionConnection>;
using NiceMockRMIConnection = testing::NiceMock<MockRMIConnection>;

TEST(FanucClientTest, TestSuccessfulLifecycle)
{
  std::atomic<bool> stream_connected = false;
  auto stream_motion_interface = std::make_unique<NiceMockStreamMotionConnection>(stream_connected);
  auto rmi_interface = std::make_unique<NiceMockRMIConnection>();
  fanuc_client::FanucClient fanuc_client("127.0.0.1", 60015, 16001, std::move(stream_motion_interface),
                                         std::move(rmi_interface), "UTF-8");

  // Reading/Writing data before starting the stream should throw an error
  const Eigen::VectorXd initial_joint_targets = Eigen::VectorXd::Zero(stream_motion::kMaxAxisNumber);
  // fit modified fanuc_client definition
  EXPECT_THROW(fanuc_client.writeJointTarget(initial_joint_targets,std::chrono::duration<double>::zero()), std::runtime_error);
  EXPECT_THROW(fanuc_client.readJointAngles(), std::runtime_error);

  // Start the real-time stream with a mock connection
  fanuc_client.startRealtimeStream();
  while (!stream_connected)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(stream_connected);

  // After starting the stream, we the first read should return the initial joint angles
  Eigen::VectorXd joint_states = fanuc_client.readJointAngles();
  EXPECT_EQ(joint_states, initial_joint_targets);

  // Writing joint targets should update the joint states eventually
  Eigen::VectorXd joint_targets = joint_states.array() + 1.0;
  while (joint_states == initial_joint_targets)
  {
    // fit modified fanuc_client definition
    fanuc_client.writeJointTarget(joint_targets,std::chrono::duration<double>::zero());
    joint_states = fanuc_client.readJointAngles();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_EQ(joint_targets, joint_states);

  // Stop the real-time stream should disconnect the stream
  fanuc_client.stopRealtimeStream();
  while (stream_connected)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_FALSE(stream_connected);
}

TEST(FanucClientTest, TestGetLimits)
{
  std::atomic<bool> stream_connected = false;
  auto stream_motion_interface = std::make_unique<MockStreamMotionConnection>(stream_connected);
  auto rmi_interface = std::make_unique<NiceMockRMIConnection>();
  fanuc_client::FanucClient fanuc_client("127.0.0.1", 60015, 16001, std::move(stream_motion_interface),
                                         std::move(rmi_interface), "UTF-8");
  const double v_peak = 1000.0;
  const double payload = 0.0;
  std::vector<double> vel_limit;
  std::vector<double> acc_limit;
  std::vector<double> jerk_limit;
  fanuc_client.getLimits(v_peak, payload, vel_limit, acc_limit, jerk_limit);
  for (int i = 0; i < stream_motion::kMaxAxisNumber; ++i)
  {
    EXPECT_EQ(vel_limit[i], 200.0f);
    EXPECT_EQ(acc_limit[i], 2000.0f);
    EXPECT_EQ(jerk_limit[i], 20000.0f);
  }
}

TEST(RMISington, OnlyOneInstanceCreated)
{
  // Create the first MockRMIConnection instance and set it as the singleton
  auto rmi_inst = std::make_unique<MockRMIConnection>();
  fanuc_client::RMISingleton::setRMIInstance(std::move(rmi_inst));

  // Retrieve the singleton instance twice and check that both references point to the same object
  auto rmi_connection_inst1 = fanuc_client::RMISingleton::getRMIInstance();
  auto rmi_connection_inst2 = fanuc_client::RMISingleton::getRMIInstance();
  EXPECT_EQ(rmi_connection_inst1.get(), rmi_connection_inst2.get());

  // Create a new MockRMIConnection instance and replace the singleton
  auto new_rmi_inst = std::make_unique<MockRMIConnection>();
  MockRMIConnection* new_rmi_inst_ptr = new_rmi_inst.get();
  fanuc_client::RMISingleton::setRMIInstance(std::move(new_rmi_inst));

  // Retrieve the singleton instance again and check that it has changed to the new object
  auto rmi_connection_inst3 = fanuc_client::RMISingleton::getRMIInstance();
  EXPECT_NE(rmi_connection_inst2.get(), rmi_connection_inst3.get());
  EXPECT_EQ(rmi_connection_inst3.get(), new_rmi_inst_ptr);
}

// An RMI server that finishes one command at a time, like the controller: while a slow FRC_Reset is still being
// executed, every other command that changes the state is answered with "Wait for Command Done".
class FakeRMIServer
{
public:
  using Clock = std::chrono::steady_clock;
  static constexpr int kWaitForCommandDone = 2556955;

  FakeRMIServer(std::chrono::milliseconds reset_duration, int program_status, std::chrono::milliseconds busy_at_start,
                int initialize_error = 0)
    : reset_duration_(reset_duration)
    , program_status_(program_status)
    , busy_until_(Clock::now() + busy_at_start)
    , initialize_error_(initialize_error)
    , listener_(listenOnFreePort(port_))
    , data_listener_(listenOnFreePort(data_port_))
    , thread_([this] { run(); })
  {
  }

  ~FakeRMIServer()
  {
    stop_ = true;
    thread_.join();
    close(listener_);
    close(data_listener_);
  }

  uint16_t port() const
  {
    return port_;
  }

  std::vector<std::string> commands()
  {
    std::scoped_lock lock(mutex_);
    return commands_;
  }

private:
  static int listenOnFreePort(uint16_t& port)
  {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    EXPECT_EQ(bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
    EXPECT_EQ(listen(fd, 1), 0);
    socklen_t length = sizeof(address);
    getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length);
    port = ntohs(address.sin_port);
    return fd;
  }

  bool readable(int fd) const
  {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    timeval wait{ 0, 5000 };
    return select(fd + 1, &set, nullptr, nullptr, &wait) > 0;
  }

  static void send(int fd, const std::string& json)
  {
    const std::string line = json + "\r\n";
    (void)!::send(fd, line.data(), line.size(), MSG_NOSIGNAL);
  }

  void run()
  {
    int client = -1, data = -1;
    bool reset_running = false;
    std::string buffer;
    while (!stop_)
    {
      if (client < 0 && readable(listener_))
      {
        client = accept(listener_, nullptr, nullptr);
      }
      if (client >= 0 && data < 0 && readable(client))
      {
        char request[256];
        (void)!recv(client, request, sizeof(request), 0);
        send(client, R"({"Communication" : "FRC_Connect_STMO", "ErrorID" : 0, "PortNumber" : )" +
                         std::to_string(data_port_) + R"(, "MajorVersion" : 6, "MinorVersion" : 0})");
        data = accept(data_listener_, nullptr, nullptr);
      }
      if (reset_running && Clock::now() >= busy_until_)
      {
        reset_running = false;
        send(data, R"({"Command" : "FRC_Reset", "ErrorID" : 0})");
      }
      if (data < 0 || !readable(data))
      {
        continue;
      }
      char bytes[1024];
      const ssize_t size = recv(data, bytes, sizeof(bytes), 0);
      if (size <= 0)
      {
        break;
      }
      buffer.append(bytes, size);
      for (size_t end; (end = buffer.find("\r\n")) != std::string::npos; buffer.erase(0, end + 2))
      {
        reset_running = answer(data, buffer.substr(0, end)) || reset_running;
      }
    }
    for (const int fd : { client, data })
    {
      if (fd >= 0)
      {
        close(fd);
      }
    }
  }

  // Returns true when it starts a reset, which is answered once it is finished.
  bool answer(int fd, const std::string& request)
  {
    const auto is = [&request](const char* name) { return request.find(name) != std::string::npos; };
    if (is("FRC_Disconnect"))
    {
      send(fd, R"({"Communication" : "FRC_Disconnect", "ErrorID" : 0})");
      return false;
    }
    if (is("FRC_GetStatus"))
    {
      send(fd, R"({"Command" : "FRC_GetStatus", "ErrorID" : 0, "ServoReady" : 1, "TPMode" : 0, "RMIMotionStatus" : 0, )"
               R"("ProgramStatus" : )" +
                   std::to_string(program_status_) +
                   R"(, "SingleStepMode" : 0, "NumberUTool" : 10, "NextSequenceID" : 1, "NumberUFrame" : 9, )"
                   R"("Override" : 10})");
      return false;
    }
    for (const char* name : { "FRC_Reset", "FRC_Abort", "FRC_Initialize" })
    {
      if (!is(name))
      {
        continue;
      }
      const bool busy = Clock::now() < busy_until_;
      {
        std::scoped_lock lock(mutex_);
        commands_.push_back(std::string(name) + (busy ? " (busy)" : ""));
      }
      if (!busy && is("FRC_Reset"))
      {
        busy_until_ = Clock::now() + reset_duration_;
        return true;
      }
      const int error = busy ? kWaitForCommandDone : is("FRC_Initialize") ? initialize_error_ : 0;
      send(fd, std::string(R"({"Command" : ")") + name + R"(", "ErrorID" : )" + std::to_string(error) +
                   (is("FRC_Initialize") ? R"(, "GroupMask" : 1})" : "}"));
    }
    return false;
  }

  const std::chrono::milliseconds reset_duration_;
  const int program_status_;
  Clock::time_point busy_until_;
  const int initialize_error_;
  uint16_t port_ = 0, data_port_ = 0;
  const int listener_, data_listener_;
  std::atomic<bool> stop_ = false;
  std::mutex mutex_;
  std::vector<std::string> commands_;
  std::thread thread_;
};

std::unique_ptr<fanuc_client::FanucClient> connectTo(const FakeRMIServer& server, std::atomic<bool>& stream_connected)
{
  return std::make_unique<fanuc_client::FanucClient>(
      "127.0.0.1", 60015, server.port(), std::make_unique<NiceMockStreamMotionConnection>(stream_connected), nullptr,
      "UTF-8");
}

TEST(StartRMI, WaitsForASlowReset)
{
  using namespace std::chrono_literals;
  std::atomic<bool> stream_connected = false;
  FakeRMIServer server(1500ms, 0, 0ms);
  auto client = connectTo(server, stream_connected);
  EXPECT_NO_THROW(client->startRMI());
  EXPECT_EQ(server.commands(), (std::vector<std::string>{ "FRC_Reset", "FRC_Initialize" }));
}

TEST(StartRMI, WaitsUntilTheControllerHasFinishedAnEarlierCommand)
{
  using namespace std::chrono_literals;
  std::atomic<bool> stream_connected = false;
  FakeRMIServer server(10ms, 2, 700ms);  // Busy at first, with a program on hold that is aborted before the reset
  auto client = connectTo(server, stream_connected);
  EXPECT_NO_THROW(client->startRMI());
  const auto commands = server.commands();
  ASSERT_GE(commands.size(), 4u);
  EXPECT_EQ(commands.front(), "FRC_Abort (busy)");
  EXPECT_EQ(std::vector<std::string>(commands.end() - 3, commands.end()),
            (std::vector<std::string>{ "FRC_Abort", "FRC_Reset", "FRC_Initialize" }));
}

TEST(StartRMI, ReportsTheControllersError)
{
  using namespace std::chrono_literals;
  std::atomic<bool> stream_connected = false;
  FakeRMIServer server(10ms, 0, 0ms, 2556934);
  auto client = connectTo(server, stream_connected);
  try
  {
    client->startRMI();
    FAIL() << "startRMI() accepted a failed FRC_Initialize";
  }
  catch (const std::runtime_error& e)
  {
    EXPECT_THAT(e.what(), testing::HasSubstr("Cannot Execute TP program"));
  }
}
