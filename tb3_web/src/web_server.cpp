/// Serve the built TB3 web dashboard on the local network interface.
///
/// Small static HTTP/1.1 file server: GET/HEAD only, no directory listing,
/// path-traversal checks, no-cache headers and MIME types for Vite assets.

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace
{
volatile sig_atomic_t g_stop = 0;

struct Options
{
  std::string directory;
  std::string host = "127.0.0.1";
  int port = 8000;
};

void handle_signal(int /*signum*/)
{
  g_stop = 1;
}

void print_usage(std::ostream & out)
{
  out <<
    "usage: web_server --directory DIRECTORY [--host HOST] [--port PORT]\n"
    "\n"
    "Serve the built TB3 web dashboard on the local network interface.\n";
}

bool parse_port(const std::string & text, int & port)
{
  try {
    size_t used = 0;
    const long value = std::stol(text, &used, 10);
    if (used != text.size() || value < 1 || value > 65535) {
      return false;
    }
    port = static_cast<int>(value);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

bool parse_args(int argc, char ** argv, Options & options, bool & show_help)
{
  show_help = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      show_help = true;
      return true;
    }

    std::string key = arg;
    std::string inline_value;
    const auto equals = arg.find('=');
    if (arg.rfind("--", 0) == 0 && equals != std::string::npos) {
      key = arg.substr(0, equals);
      inline_value = arg.substr(equals + 1);
    }

    auto take_value = [&](std::string & out) -> bool {
      if (!inline_value.empty()) {
        out = inline_value;
        return true;
      }
      if (i + 1 >= argc) {
        return false;
      }
      out = argv[++i];
      return true;
    };

    if (key == "--directory") {
      std::string value;
      if (!take_value(value)) {
        std::cerr << "web_server: argument --directory: expected one argument\n";
        return false;
      }
      options.directory = value;
      continue;
    }
    if (key == "--host") {
      std::string value;
      if (!take_value(value)) {
        std::cerr << "web_server: argument --host: expected one argument\n";
        return false;
      }
      options.host = value;
      continue;
    }
    if (key == "--port") {
      std::string value;
      if (!take_value(value)) {
        std::cerr << "web_server: argument --port: expected one argument\n";
        return false;
      }
      if (!parse_port(value, options.port)) {
        std::cerr << "web_server: invalid port: '" << value << "'\n";
        return false;
      }
      continue;
    }
    std::cerr << "web_server: unrecognized argument: " << arg << "\n";
    return false;
  }
  if (options.directory.empty()) {
    std::cerr << "web_server: --directory is required\n";
    return false;
  }
  return true;
}

bool send_all(int fd, const char * data, size_t len)
{
  while (len > 0) {
    const ssize_t sent = send(fd, data, len, MSG_NOSIGNAL);
    if (sent < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    if (sent == 0) {
      return false;
    }
    data += sent;
    len -= static_cast<size_t>(sent);
  }
  return true;
}

void send_error(
  int fd, int status, const std::string & reason, const std::string & message,
  const std::string & extra_headers = "")
{
  const std::string body = reason + ": " + message + "\n";
  std::ostringstream response;
  response << "HTTP/1.1 " << status << " " << reason << "\r\n"
           << "Content-Type: text/plain; charset=utf-8\r\n"
           << "Content-Length: " << body.size() << "\r\n"
           << "Cache-Control: no-cache\r\n"
           << "Connection: close\r\n"
           << extra_headers
           << "\r\n"
           << body;
  const std::string data = response.str();
  send_all(fd, data.data(), data.size());
}

int hex_value(char c)
{
  if (c >= '0' && c <= '9') {
    return c - '0';
  }
  if (c >= 'a' && c <= 'f') {
    return 10 + (c - 'a');
  }
  if (c >= 'A' && c <= 'F') {
    return 10 + (c - 'A');
  }
  return -1;
}

bool url_decode(const std::string & input, std::string & output)
{
  output.clear();
  output.reserve(input.size());
  for (size_t i = 0; i < input.size(); ++i) {
    const char c = input[i];
    if (c == '%') {
      if (i + 2 >= input.size()) {
        return false;
      }
      const int hi = hex_value(input[i + 1]);
      const int lo = hex_value(input[i + 2]);
      if (hi < 0 || lo < 0) {
        return false;
      }
      const char decoded = static_cast<char>((hi << 4) | lo);
      if (decoded == '\0') {
        return false;
      }
      output.push_back(decoded);
      i += 2;
    } else {
      output.push_back(c);
    }
  }
  return true;
}

std::string mime_for(const fs::path & path)
{
  std::string ext = path.extension().string();
  std::transform(
    ext.begin(), ext.end(), ext.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  if (ext == ".html" || ext == ".htm") {
    return "text/html; charset=utf-8";
  }
  if (ext == ".js" || ext == ".mjs") {
    return "text/javascript; charset=utf-8";
  }
  if (ext == ".css") {
    return "text/css; charset=utf-8";
  }
  if (ext == ".json" || ext == ".map") {
    return "application/json";
  }
  if (ext == ".svg") {
    return "image/svg+xml";
  }
  if (ext == ".png") {
    return "image/png";
  }
  if (ext == ".jpg" || ext == ".jpeg") {
    return "image/jpeg";
  }
  if (ext == ".gif") {
    return "image/gif";
  }
  if (ext == ".webp") {
    return "image/webp";
  }
  if (ext == ".ico") {
    return "image/x-icon";
  }
  if (ext == ".wasm") {
    return "application/wasm";
  }
  if (ext == ".woff2") {
    return "font/woff2";
  }
  if (ext == ".woff") {
    return "font/woff";
  }
  if (ext == ".ttf") {
    return "font/ttf";
  }
  if (ext == ".txt") {
    return "text/plain; charset=utf-8";
  }
  return "application/octet-stream";
}

std::string read_request(int fd)
{
  std::string data;
  char buffer[4096];
  while (data.size() < 16384) {
    const ssize_t received = recv(fd, buffer, sizeof(buffer), 0);
    if (received < 0) {
      if (errno == EINTR) {
        continue;
      }
      break;
    }
    if (received == 0) {
      break;
    }
    data.append(buffer, static_cast<size_t>(received));
    if (data.find("\r\n\r\n") != std::string::npos) {
      break;
    }
  }
  return data;
}

void handle_client(int fd, const fs::path & root)
{
  struct FdGuard
  {
    int fd;
    ~FdGuard()
    {
      if (fd >= 0) {
        close(fd);
      }
    }
  } guard{fd};

  struct timeval timeout
  {
    5, 0
  };
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

  const std::string request = read_request(fd);
  const auto line_end = request.find("\r\n");
  if (line_end == std::string::npos) {
    send_error(fd, 400, "Bad Request", "malformed request");
    return;
  }

  std::istringstream request_line(request.substr(0, line_end));
  std::string method;
  std::string target;
  std::string version;
  if (!(request_line >> method >> target >> version)) {
    send_error(fd, 400, "Bad Request", "malformed request line");
    return;
  }
  if (version.rfind("HTTP/1.", 0) != 0) {
    send_error(fd, 400, "Bad Request", "unsupported HTTP version");
    return;
  }
  if (method != "GET" && method != "HEAD") {
    send_error(fd, 405, "Method Not Allowed", "only GET and HEAD are supported",
      "Allow: GET, HEAD\r\n");
    return;
  }
  if (target.empty() || target[0] != '/') {
    send_error(fd, 400, "Bad Request", "invalid request target");
    return;
  }

  const auto query_pos = target.find_first_of("?#");
  const std::string raw_path = target.substr(0, query_pos);
  std::string decoded_path;
  if (!url_decode(raw_path, decoded_path) ||
    decoded_path.empty() || decoded_path[0] != '/')
  {
    send_error(fd, 400, "Bad Request", "invalid request path");
    return;
  }

  fs::path relative;
  size_t start = 1;
  while (start <= decoded_path.size()) {
    const auto slash = decoded_path.find('/', start);
    const std::string segment = decoded_path.substr(
      start, slash == std::string::npos ? std::string::npos : slash - start);
    if (!segment.empty() && segment != ".") {
      if (segment == ".." || segment.find('\\') != std::string::npos) {
        send_error(fd, 404, "Not Found", "file not found");
        return;
      }
      relative /= fs::path(segment);
    }
    if (slash == std::string::npos) {
      break;
    }
    start = slash + 1;
  }
  if (relative.empty()) {
    relative = fs::path("index.html");
  }

  std::error_code ec;
  fs::path candidate = root / relative;
  if (!fs::exists(candidate, ec) || ec) {
    send_error(fd, 404, "Not Found", "file not found");
    return;
  }
  if (fs::is_directory(candidate, ec) && !ec) {
    candidate /= "index.html";
    if (!fs::exists(candidate, ec) || ec) {
      send_error(fd, 404, "Not Found", "file not found");
      return;
    }
  }
  if (!fs::is_regular_file(candidate, ec) || ec) {
    send_error(fd, 404, "Not Found", "file not found");
    return;
  }

  const auto size = fs::file_size(candidate, ec);
  if (ec) {
    send_error(fd, 500, "Internal Server Error", "cannot read file size");
    return;
  }
  std::ifstream file(candidate, std::ios::binary);
  if (!file) {
    send_error(fd, 500, "Internal Server Error", "cannot open file");
    return;
  }

  std::ostringstream headers;
  headers << "HTTP/1.1 200 OK\r\n"
          << "Content-Type: " << mime_for(candidate) << "\r\n"
          << "Content-Length: " << size << "\r\n"
          << "Cache-Control: no-cache\r\n"
          << "Connection: close\r\n"
          << "\r\n";
  const std::string header_data = headers.str();
  if (!send_all(fd, header_data.data(), header_data.size())) {
    return;
  }
  if (method == "HEAD") {
    return;
  }

  char buffer[16384];
  while (file) {
    file.read(buffer, sizeof(buffer));
    const std::streamsize got = file.gcount();
    if (got <= 0) {
      break;
    }
    if (!send_all(fd, buffer, static_cast<size_t>(got))) {
      break;
    }
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  Options options;
  bool show_help = false;
  if (!parse_args(argc, argv, options, show_help)) {
    print_usage(std::cerr);
    return 1;
  }
  if (show_help) {
    print_usage(std::cout);
    return 0;
  }

  std::error_code ec;
  const fs::path root = fs::weakly_canonical(fs::absolute(options.directory, ec), ec);
  if (ec || !fs::is_regular_file(root / "index.html", ec) || ec) {
    std::cerr << "web_server: " << options.directory
              << "/index.html not found; rebuild the dashboard\n";
    return 1;
  }

  struct addrinfo hints {};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE;
  struct addrinfo * addresses = nullptr;
  const std::string port_text = std::to_string(options.port);
  const int lookup = getaddrinfo(
    options.host.c_str(), port_text.c_str(), &hints, &addresses);
  if (lookup != 0) {
    std::cerr << "web_server: cannot resolve " << options.host << ": "
              << gai_strerror(lookup) << "\n";
    return 1;
  }

  int listen_fd = -1;
  for (struct addrinfo * addr = addresses; addr != nullptr; addr = addr->ai_next) {
    const int fd = socket(addr->ai_family, addr->ai_socktype, addr->ai_protocol);
    if (fd < 0) {
      continue;
    }
    const int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (bind(fd, addr->ai_addr, addr->ai_addrlen) == 0 &&
      listen(fd, 64) == 0)
    {
      listen_fd = fd;
      break;
    }
    close(fd);
  }
  freeaddrinfo(addresses);
  if (listen_fd < 0) {
    std::cerr << "web_server: cannot bind " << options.host << ":"
              << options.port << ": " << std::strerror(errno) << "\n";
    return 1;
  }

  struct sigaction action {};
  action.sa_handler = handle_signal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = 0;
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);
  signal(SIGPIPE, SIG_IGN);

  std::cout << "tb3_web dashboard: http://" << options.host << ":"
            << options.port << " (serving " << root.string() << ")"
            << std::endl;

  while (!g_stop) {
    struct pollfd poll_fd
    {
      listen_fd, POLLIN, 0
    };
    const int ready = poll(&poll_fd, 1, 250);
    if (ready < 0) {
      if (errno == EINTR) {
        continue;
      }
      std::cerr << "web_server: poll failed: " << std::strerror(errno) << "\n";
      break;
    }
    if (ready == 0) {
      continue;
    }
    if ((poll_fd.revents & POLLIN) == 0) {
      if (poll_fd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        break;
      }
      continue;
    }

    struct sockaddr_storage client_addr {};
    socklen_t client_len = sizeof(client_addr);
    const int client_fd = accept(
      listen_fd, reinterpret_cast<struct sockaddr *>(&client_addr), &client_len);
    if (client_fd < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (g_stop) {
        break;
      }
      continue;
    }
    try {
      std::thread([client_fd, root]() {handle_client(client_fd, root);}).detach();
    } catch (const std::exception & exc) {
      std::cerr << "web_server: cannot start handler thread: " << exc.what() << "\n";
      close(client_fd);
    }
  }

  close(listen_fd);
  return 0;
}
