#pragma once

#include <memory>
#include <string>

namespace httplib {
class Server;
}

namespace lekiwi {

class Controller;

struct HttpServerConfig {
  std::string host = "0.0.0.0";
  int port = 8080;
  std::string www_dir = "/opt/lekiwi/www";
};

// Owns httplib::Server instance; all handlers delegate to Controller.
class WebServer {
 public:
  WebServer(Controller& ctrl, HttpServerConfig cfg);
  ~WebServer();

  bool listen();      // Blocking until stop() is called or listen fails.
  void stop();        // Thread-safe stop request.
  std::string lastError() const;

 private:
  Controller& ctrl_;
  HttpServerConfig cfg_;
  std::unique_ptr<httplib::Server> svr_;
};

}  // namespace lekiwi
