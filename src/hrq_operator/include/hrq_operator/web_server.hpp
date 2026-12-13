#ifndef HRQ_OPERATOR__WEB_SERVER_HPP_
#define HRQ_OPERATOR__WEB_SERVER_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include "boost/asio/io_context.hpp"
#include "boost/asio/ip/tcp.hpp"

namespace hrq_operator
{

/// The answer to one request.
struct Reply
{
  unsigned status{200};
  std::string content_type{"text/plain"};
  std::string body;
  std::string frame;  // number of the picture in the body, sent as the Frame-Number header
};

/// Small read-only web server: answers GET requests by calling `handler` with the path and query.
/// Every other method is refused. Runs in its own thread until destroyed.
class WebServer
{
public:
  using Handler = std::function<Reply (const std::string & target)>;

  /// Throws boost::system::system_error when the address cannot be opened. Port 0 = any free port.
  WebServer(const std::string & address, std::uint16_t port, Handler handler);
  ~WebServer();
  WebServer(const WebServer &) = delete;
  WebServer & operator=(const WebServer &) = delete;

  /// The port in use, also when 0 was asked for.
  std::uint16_t port() const;

private:
  /// Wait for the next browser connection.
  void accept();

  Handler handler_;
  boost::asio::io_context io_{1};
  boost::asio::ip::tcp::acceptor acceptor_;
  std::uint16_t port_{0};
  std::thread thread_;
};

}  // namespace hrq_operator

#endif  // HRQ_OPERATOR__WEB_SERVER_HPP_
