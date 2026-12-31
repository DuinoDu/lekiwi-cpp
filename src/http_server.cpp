#include "lekiwi/http_server.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <string>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "lekiwi/controller.hpp"

namespace lekiwi {

namespace {

using json = nlohmann::json;

struct SseChannel {
  std::mutex m;
  std::condition_variable cv;
  std::deque<std::string> q;
  bool closed = false;
};

struct SseSubscription {
  Controller* ctrl = nullptr;
  int lid = -1;
  std::shared_ptr<SseChannel> ch;

  ~SseSubscription() {
    if (ctrl && lid >= 0) ctrl->removeListener(lid);
    if (ch) {
      {
        std::lock_guard<std::mutex> lk(ch->m);
        ch->closed = true;
      }
      ch->cv.notify_all();
    }
  }
};

void addCommonHeaders(httplib::Response& res) {
  res.set_header("Access-Control-Allow-Origin", "*");
  res.set_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  res.set_header("Access-Control-Allow-Headers", "Content-Type");
}

}  // namespace

WebServer::WebServer(Controller& ctrl, HttpServerConfig cfg)
    : ctrl_(ctrl), cfg_(std::move(cfg)), svr_(std::make_unique<httplib::Server>()) {
  svr_->new_task_queue = [] { return new httplib::ThreadPool(48); };
  svr_->set_keep_alive_max_count(100);
  svr_->set_keep_alive_timeout(10);
  svr_->set_read_timeout(10);
  svr_->set_write_timeout(10);

  svr_->set_default_headers({
      {"Access-Control-Allow-Origin", "*"},
      {"Access-Control-Allow-Methods", "GET, POST, OPTIONS"},
      {"Access-Control-Allow-Headers", "Content-Type"},
  });

  svr_->Options(".*", [](const httplib::Request&, httplib::Response& res) {
    addCommonHeaders(res);
    res.status = 204;
  });

  svr_->Get("/api/health", [](const httplib::Request&, httplib::Response& res) {
    res.set_header("Cache-Control", "no-store");
    res.set_content("{\"ok\":true}", "application/json; charset=utf-8");
  });

  svr_->Get("/api/state", [this](const httplib::Request&, httplib::Response& res) {
    res.set_header("Cache-Control", "no-store");
    try {
      json st = json::parse(ctrl_.latestStateJson());
      json body = {{"ok", true}, {"state", st}, {"bridgeAlive", true}};
      res.set_content(body.dump(), "application/json; charset=utf-8");
    } catch (const std::exception& e) {
      res.status = 500;
      json body = {{"ok", false}, {"error", e.what()}, {"bridgeAlive", false}};
      res.set_content(body.dump(), "application/json; charset=utf-8");
    }
  });

  svr_->Get("/api/events", [this](const httplib::Request&, httplib::Response& res) {
    res.set_header("Cache-Control", "no-store");
    res.set_header("Connection", "keep-alive");
    res.set_header("X-Accel-Buffering", "no");

    auto ch = std::make_shared<SseChannel>();
    int lid = ctrl_.addListener([ch](const std::string& frame) {
      {
        std::lock_guard<std::mutex> lk(ch->m);
        if (ch->closed) return;
        if (ch->q.size() >= 2) ch->q.pop_front();  // drop oldest, keep freshest state
        ch->q.push_back(frame);
      }
      ch->cv.notify_all();
    });

    auto sub = std::make_shared<SseSubscription>();
    sub->ctrl = &ctrl_;
    sub->lid = lid;
    sub->ch = ch;

    // Immediately deliver current state snapshot to the new client.
    {
      std::lock_guard<std::mutex> lk(ch->m);
      ch->q.push_back(ctrl_.latestStateJson());
    }

    res.set_chunked_content_provider(
        "text/event-stream; charset=utf-8",
        [ch, sub](size_t, httplib::DataSink& sink) -> bool {
          std::string out;
          {
            std::unique_lock<std::mutex> lk(ch->m);
            ch->cv.wait_for(lk, std::chrono::milliseconds(1200),
                            [&] { return ch->closed || !ch->q.empty(); });
            if (ch->closed) {
              lk.unlock();
              if (sink.done) sink.done();
              return false;
            }
            if (!ch->q.empty()) {
              out.reserve(4096 * ch->q.size());
              while (!ch->q.empty()) {
                out += "data: ";
                out += ch->q.front();
                out += "\n\n";
                ch->q.pop_front();
              }
            } else {
              out = ": ping\n\n";
            }
          }
          if (!sink.is_writable || !sink.is_writable()) {
            if (sink.done) sink.done();
            return false;
          }
          if (!sink.write(out.data(), out.size())) {
            if (sink.done) sink.done();
            return false;
          }
          return true;
        });
  });

  svr_->Post("/api/cmd", [this](const httplib::Request& req, httplib::Response& res) {
    res.set_header("Cache-Control", "no-store");
    static std::atomic<int> seq{1};
    try {
      json body = json::parse(req.body);
      if (!body.is_object() || !body.contains("cmd") || !body["cmd"].is_string()) {
        res.status = 400;
        res.set_content(json({{"type", "reply"}, {"ok", false}, {"error", "请求体必须是包含 cmd 的 JSON"}}).dump(),
                        "application/json; charset=utf-8");
        return;
      }
      std::string id = "srv-" + std::to_string(seq.fetch_add(1));
      body["id"] = id;
      std::string cmd = body["cmd"].get<std::string>();
      int timeout_ms = 8000;
      if (cmd == "connect") timeout_ms = 25000;
      if (cmd == "arm_zero") timeout_ms = 12000;

      json reply = ctrl_.handleCommand(std::move(body), timeout_ms);
      bool ok = reply.value("ok", false);
      res.status = ok ? 200 : 409;
      res.set_content(reply.dump(), "application/json; charset=utf-8");
    } catch (const std::exception& e) {
      res.status = 400;
      res.set_content(json({{"type", "reply"}, {"ok", false}, {"error", std::string("JSON 解析失败: ") + e.what()}}).dump(),
                      "application/json; charset=utf-8");
    }
  });

  svr_->set_file_extension_and_mimetype_mapping("stl", "application/octet-stream");
  svr_->set_file_extension_and_mimetype_mapping("wasm", "application/wasm");

  std::error_code ec;
  bool www_ok = std::filesystem::exists(cfg_.www_dir, ec) &&
                std::filesystem::is_directory(cfg_.www_dir, ec);
  if (www_ok) {
    if (!svr_->set_mount_point("/", cfg_.www_dir)) {
      std::cerr << "[lekiwi] failed to mount www dir: " << cfg_.www_dir << std::endl;
    }
  } else {
    std::cerr << "[lekiwi] warning: www dir missing: " << cfg_.www_dir << std::endl;
    svr_->Get("/", [](const httplib::Request&, httplib::Response& res) {
      res.status = 503;
      res.set_content("Web assets directory not found", "text/plain; charset=utf-8");
    });
  }
}

WebServer::~WebServer() { stop(); }

bool WebServer::listen() {
  bool ok = svr_->listen(cfg_.host, cfg_.port);
  if (!ok && svr_->is_running() == false) {
    std::cerr << "[lekiwi] http listen returned false on " << cfg_.host << ":" << cfg_.port << std::endl;
  }
  return ok;
}

void WebServer::stop() { svr_->stop(); }

std::string WebServer::lastError() const { return ""; }

}  // namespace lekiwi
