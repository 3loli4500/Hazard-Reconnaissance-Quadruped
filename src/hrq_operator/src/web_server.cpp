#include "hrq_operator/web_server.hpp"

#include <chrono>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "boost/asio/post.hpp"
#include "boost/asio/steady_timer.hpp"
#include "boost/beast/core.hpp"
#include "boost/beast/http.hpp"

namespace hrq_operator
{

namespace
{

namespace beast = boost::beast;
namespace http = boost::beast::http;
using boost::asio::ip::tcp;

constexpr std::chrono::seconds kIdleLimit{30};     // silent connections are closed
constexpr std::chrono::milliseconds kAcceptRetry{100};
constexpr std::size_t kMaxRequestBody = 1024;      // bytes; GET requests have none
constexpr std::size_t kMaxRequestHeader = 8192;    // bytes

/// One browser connection: read a request, answer it, repeat.
class Session : public std::enable_shared_from_this<Session>
{
public:
  Session(tcp::socket && socket, const WebServer::Handler & handler)
  : stream_(std::move(socket)), handler_(handler) {}

  /// Wait for the next request on this connection.
  void read()
  {
    parser_.emplace();
    parser_->body_limit(kMaxRequestBody);
    parser_->header_limit(kMaxRequestHeader);
    stream_.expires_after(kIdleLimit);
    http::async_read(
      stream_, buffer_, *parser_,
      [self = shared_from_this()](beast::error_code error, std::size_t) {
        if (!error) {
          self->answer();
        }
      });
  }

private:
  /// Get the handler's answer; anything but GET is refused.
  Reply reply_to(const http::request<http::string_body> & request) const
  {
    if (request.method() != http::verb::get) {
      return {405, "text/plain", "read-only\n", ""};
    }
    try {
      return handler_(std::string(request.target()));
    } catch (const std::exception & error) {
      return {500, "text/plain", std::string(error.what()) + "\n", ""};
    }
  }

  /// Send the answer, then wait for the next request.
  void answer()
  {
    const auto & request = parser_->get();
    Reply reply = reply_to(request);
    response_ = {};
    response_.version(request.version());
    response_.keep_alive(request.keep_alive());
    response_.result(reply.status);
    response_.set(http::field::content_type, reply.content_type);
    response_.set(http::field::cache_control, "no-store");
    response_.set("X-Content-Type-Options", "nosniff");
    response_.set("Content-Security-Policy", "default-src 'self'; img-src 'self' blob: data:");
    if (!reply.frame.empty()) {
      response_.set("Frame-Number", reply.frame);
    }
    response_.body() = std::move(reply.body);
    response_.prepare_payload();
    stream_.expires_after(kIdleLimit);
    http::async_write(
      stream_, response_,
      [self = shared_from_this()](beast::error_code error, std::size_t) {
        if (!error && self->response_.keep_alive()) {
          self->read();
        }
      });
  }

  beast::tcp_stream stream_;
  const WebServer::Handler & handler_;
  beast::flat_buffer buffer_;
  std::optional<http::request_parser<http::string_body>> parser_;
  http::response<http::string_body> response_;
};

}  // namespace

WebServer::WebServer(const std::string & address, std::uint16_t port, Handler handler)
: handler_(std::move(handler)), acceptor_(io_)
{
  const tcp::endpoint endpoint(boost::asio::ip::make_address(address), port);
  acceptor_.open(endpoint.protocol());
  acceptor_.set_option(boost::asio::socket_base::reuse_address(true));
  acceptor_.bind(endpoint);
  acceptor_.listen();
  port_ = acceptor_.local_endpoint().port();
  accept();
  thread_ = std::thread([this]() {io_.run();});
}

WebServer::~WebServer()
{
  io_.stop();
  thread_.join();
}

std::uint16_t WebServer::port() const
{
  return port_;
}

void WebServer::accept()
{
  acceptor_.async_accept(
    [this](beast::error_code error, tcp::socket socket) {
      if (!error) {
        std::make_shared<Session>(std::move(socket), handler_)->read();
        accept();
        return;
      }
      // For example out of file handles: wait a moment instead of spinning.
      auto retry = std::make_shared<boost::asio::steady_timer>(io_, kAcceptRetry);
      retry->async_wait([this, retry](beast::error_code) {accept();});
    });
}

}  // namespace hrq_operator
