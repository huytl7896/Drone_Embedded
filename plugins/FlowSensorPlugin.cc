// Local-only image/range transport. No model position or velocity is exported.
#include <gazebo/gazebo.hh>
#include <gazebo/sensors/sensors.hh>
#include <gazebo/rendering/Camera.hh>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <vector>

namespace gazebo {
class FlowSensorPlugin : public SensorPlugin {
 public:
  ~FlowSensorPlugin() override { connection.reset(); if (fd >= 0) close(fd); }
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr) override {
    camera = std::dynamic_pointer_cast<sensors::CameraSensor>(sensor);
    ray = std::dynamic_pointer_cast<sensors::RaySensor>(sensor);
    fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    destination.sin_family = AF_INET;
    destination.sin_port = htons(9070);
    inet_pton(AF_INET, "127.0.0.1", &destination.sin_addr);
    if (camera) connection = camera->Camera()->ConnectNewImageFrame(
        std::bind(&FlowSensorPlugin::Image, this, std::placeholders::_1,
          std::placeholders::_2, std::placeholders::_3, std::placeholders::_4,
          std::placeholders::_5));
    else if (ray) connection = ray->ConnectUpdated(std::bind(&FlowSensorPlugin::Range, this));
    else gzerr << "FlowSensorPlugin requires a camera or ray sensor\n";
    sensor->SetActive(true);
  }
 private:
  // Explicit little-endian wire protocol (Gazebo host must be little endian).
  template<class T> void Append(std::vector<unsigned char>& p, const T& value) {
    const auto *b = reinterpret_cast<const unsigned char*>(&value);
    p.insert(p.end(), b, b + sizeof(T));
  }
  void Send(const std::vector<unsigned char>& packet) {
    sendto(fd, packet.data(), packet.size(), MSG_DONTWAIT,
      reinterpret_cast<sockaddr*>(&destination), sizeof(destination));
  }
  void Image(const unsigned char* data, unsigned w, unsigned h, unsigned depth,
             const std::string&) {
    if (w*h > 60000 || (depth != 1 && depth != 3)) return;
    std::vector<unsigned char> packet{'F','L','O','1'};
    Append(packet, camera->LastMeasurementTime().Double());
    Append(packet, uint16_t(w)); Append(packet, uint16_t(h));
    Append(packet, float(camera->Camera()->HFOV().Radian()));
    for (unsigned i=0; i<w*h; ++i)
      packet.push_back(depth == 1 ? data[i] :
        (77u*data[3*i]+150u*data[3*i+1]+29u*data[3*i+2]) >> 8);
    Send(packet);
  }
  void Range() {
    double distance = ray->Range(0);
    float value = std::isfinite(distance) && distance > .02 && distance < 2.5
      ? float(distance) : -1.f;
    std::vector<unsigned char> packet{'T','O','F','1'};
    Append(packet, ray->LastMeasurementTime().Double()); Append(packet, value);
    Send(packet);
  }
  int fd = -1;
  sockaddr_in destination{};
  sensors::CameraSensorPtr camera;
  sensors::RaySensorPtr ray;
  event::ConnectionPtr connection;
};
GZ_REGISTER_SENSOR_PLUGIN(FlowSensorPlugin)
}
