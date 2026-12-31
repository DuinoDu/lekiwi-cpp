#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>

#include "lekiwi/controller.hpp"
#include "lekiwi/feetech_bus.hpp"
#include "lekiwi/http_server.hpp"

namespace {

lekiwi::WebServer* g_server = nullptr;

void onSignal(int) {
  if (g_server) g_server->stop();
}

std::string defaultPort() {
  const char* env = std::getenv("LEKIWI_PORT");
  if (env && *env) return env;
  return "/dev/ttyUSB0";
}

}  // namespace

int main(int argc, char** argv) {
  std::string serial_port = defaultPort();
  std::string host = "0.0.0.0";
  int http_port = 8080;
  std::string www_dir = "/opt/lekiwi/www";
  std::string config_dir = "/opt/lekiwi";
  int bus_timeout_ms = 30;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) return "";
      return argv[++i];
    };
    if (a == "--port") {
      serial_port = next();
    } else if (a == "--host") {
      host = next();
    } else if (a == "--http-port") {
      http_port = std::stoi(next());
    } else if (a == "--www-dir") {
      www_dir = next();
    } else if (a == "--config-dir") {
      config_dir = next();
    } else if (a == "--bus-timeout") {
      bus_timeout_ms = std::stoi(next());
    } else if (a == "--help" || a == "-h") {
      std::cout << "Usage: lekiwi-server [--port /dev/ttyUSB0] [--host 0.0.0.0] [--http-port 8080]\n"
                   "                      [--www-dir /opt/lekiwi/www] [--config-dir /opt/lekiwi]\n";
      return 0;
    }
  }

  std::error_code ec;
  std::filesystem::create_directories(config_dir, ec);

  auto bus = std::make_unique<lekiwi::SerialFeetechBus>(bus_timeout_ms);
  auto controller = std::make_unique<lekiwi::Controller>(std::move(bus), serial_port, config_dir);
  controller->start();

  lekiwi::HttpServerConfig cfg;
  cfg.host = host;
  cfg.port = http_port;
  cfg.www_dir = www_dir;
  lekiwi::WebServer server(*controller, cfg);
  g_server = &server;

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  std::signal(SIGPIPE, SIG_IGN);

  std::cout << "[lekiwi] HTTP server listening on http://" << host << ":" << http_port
            << " serial=" << serial_port << std::endl;
  bool ok = server.listen();
  std::cout << "[lekiwi] HTTP server stopped, cleaning up hardware..." << std::endl;
  controller->stop();
  return ok ? 0 : 1;
}
