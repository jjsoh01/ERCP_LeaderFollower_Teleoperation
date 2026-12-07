#include "util.hpp"

#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <ctime>
#include <fstream>
#include <sstream>
#include <sys/stat.h>

// ---- time ---------------------------------------------------------------
double now() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void sleep_abs(const timespec& ts) {
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
    if (g_stop) return;
  }
}

void sleep_until(double t) {
  timespec ts;
  ts.tv_sec = (time_t)std::floor(t);
  ts.tv_nsec = (long)((t - std::floor(t)) * 1e9);
  sleep_abs(ts);
}

void sleep_s(double s) {
  if (s > 0) sleep_until(now() + s);
}

// ---- stop ---------------------------------------------------------------
std::atomic<bool> g_stop{false};

static void on_sigint(int) { g_stop = true; }

void install_sigint() {
  struct sigaction sa {};
  sa.sa_handler = on_sigint;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;              // no SA_RESTART: blocking reads return EINTR
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
}

void check_stop() {
  if (g_stop) throw Interrupted();
}

// ---- formatting -----------------------------------------------------------
std::string fmt(const char* f, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, f);
  int n = vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  if (n < (int)sizeof buf) return std::string(buf, n < 0 ? 0 : n);
  std::string s(n + 1, '\0');
  va_start(ap, f);
  vsnprintf(&s[0], s.size(), f, ap);
  va_end(ap);
  s.resize(n);
  return s;
}

std::string vec_str(const double* v, int n, int prec) {
  std::string s = "[";
  for (int i = 0; i < n; ++i) {
    double x = v[i];
    if (x == 0.0) x = 0.0;       // no "-0.00"
    s += fmt(" %.*f", prec, x);
  }
  return s + " ]";
}

std::string tuple_str(const int* v, int n) {
  std::string s = "(";
  for (int i = 0; i < n; ++i) s += (i ? ", " : "") + std::to_string(v[i]);
  return s + ")";
}

bool file_exists(const std::string& path) {
  struct stat st;
  return stat(path.c_str(), &st) == 0;
}

std::string json_str(const std::string& s) {
  std::string o = "\"";
  for (unsigned char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) {
          char b[8];
          snprintf(b, sizeof b, "\\u%04x", c);
          o += b;
        } else {
          o += (char)c;
        }
    }
  }
  return o + "\"";
}

// ---- command line -----------------------------------------------------------
void Args::flag(const std::string& name, const std::string& help) {
  order_.push_back(name);
  items_[name] = Item{true, "", help, ""};
}

void Args::opt(const std::string& name, const std::string& def, const std::string& help) {
  order_.push_back(name);
  items_[name] = Item{false, def, help, def};
}

void Args::usage() const {
  printf("usage: %s [options]\n%s\n\noptions:\n", prog_.c_str(), desc_.c_str());
  for (const auto& n : order_) {
    const Item& it = items_.at(n);
    std::string left = "  " + n + (it.is_flag ? "" : " VALUE");
    printf("%-26s %s", left.c_str(), it.help.c_str());
    if (!it.is_flag && !it.def.empty()) printf(" (default %s)", it.def.c_str());
    printf("\n");
  }
}

void Args::parse(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i], val;
    bool has_val = false;
    if (a == "-h" || a == "--help") {
      usage();
      std::exit(0);
    }
    if (a == "--describe") {   // machine-readable option list (used by the web UI server)
      std::string o = "{\"prog\": " + json_str(prog_) + ", \"desc\": " + json_str(desc_) + ", \"options\": [";
      for (size_t k = 0; k < order_.size(); ++k) {
        const Item& it = items_.at(order_[k]);
        o += std::string(k ? ", " : "") + "{\"name\": " + json_str(order_[k]) +
             ", \"flag\": " + (it.is_flag ? "true" : "false") + ", \"default\": " + json_str(it.def) +
             ", \"help\": " + json_str(it.help) + "}";
      }
      printf("%s]}\n", o.c_str());
      std::exit(0);
    }
    auto eq = a.find('=');
    if (eq != std::string::npos) {
      val = a.substr(eq + 1);
      a = a.substr(0, eq);
      has_val = true;
    }
    auto it = items_.find(a);
    if (it == items_.end()) {
      fprintf(stderr, "%s: unknown option %s (try -h)\n", prog_.c_str(), a.c_str());
      std::exit(2);
    }
    Item& item = it->second;
    item.set = true;
    if (item.is_flag) {
      item.val = "1";
      continue;
    }
    if (!has_val) {
      if (i + 1 >= argc) {
        fprintf(stderr, "%s: %s needs a value\n", prog_.c_str(), a.c_str());
        std::exit(2);
      }
      val = argv[++i];
    }
    item.val = val;
  }
}

bool Args::on(const std::string& name) const { return items_.at(name).set; }
bool Args::given(const std::string& name) const { return items_.at(name).set; }
std::string Args::str(const std::string& name) const { return items_.at(name).val; }

double Args::num(const std::string& name) const {
  const std::string& v = items_.at(name).val;
  char* end = nullptr;
  double x = strtod(v.c_str(), &end);
  if (v.empty() || *end) {
    fprintf(stderr, "%s: %s: not a number: '%s'\n", prog_.c_str(), name.c_str(), v.c_str());
    std::exit(2);
  }
  return x;
}

long Args::integer(const std::string& name) const {
  const std::string& v = items_.at(name).val;
  char* end = nullptr;
  long x = strtol(v.c_str(), &end, 0);
  if (v.empty() || *end) {
    fprintf(stderr, "%s: %s: not an integer: '%s'\n", prog_.c_str(), name.c_str(), v.c_str());
    std::exit(2);
  }
  return x;
}

// ---- JSON -----------------------------------------------------------------
namespace {
struct Parser {
  const std::string& s;
  size_t i = 0;
  explicit Parser(const std::string& text) : s(text) {}

  [[noreturn]] void fail(const char* what) {
    throw std::runtime_error(fmt("JSON: %s at offset %zu", what, i));
  }
  void ws() {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) ++i;
  }
  bool lit(const char* w) {
    size_t n = strlen(w);
    if (s.compare(i, n, w) == 0) {
      i += n;
      return true;
    }
    return false;
  }
  std::string str() {
    std::string out;
    ++i;   // opening quote
    while (i < s.size() && s[i] != '"') {
      char c = s[i++];
      if (c == '\\' && i < s.size()) {
        char e = s[i++];
        switch (e) {
          case 'n': out += '\n'; break;
          case 't': out += '\t'; break;
          case 'r': out += '\r'; break;
          case 'b': out += '\b'; break;
          case 'f': out += '\f'; break;
          case 'u': {   // keep ASCII only; others become '?'
            unsigned cp = (unsigned)strtoul(s.substr(i, 4).c_str(), nullptr, 16);
            i += 4;
            out += cp < 128 ? (char)cp : '?';
            break;
          }
          default: out += e;
        }
      } else {
        out += c;
      }
    }
    if (i >= s.size()) fail("unterminated string");
    ++i;
    return out;
  }
  Json value() {
    ws();
    if (i >= s.size()) fail("unexpected end");
    Json j;
    char c = s[i];
    if (c == '{') {
      j.t = Json::Obj;
      ++i;
      ws();
      if (s[i] == '}') { ++i; return j; }
      for (;;) {
        ws();
        if (s[i] != '"') fail("expected key");
        std::string k = str();
        ws();
        if (s[i] != ':') fail("expected ':'");
        ++i;
        j.o.emplace_back(k, value());
        ws();
        if (s[i] == ',') { ++i; continue; }
        if (s[i] == '}') { ++i; return j; }
        fail("expected ',' or '}'");
      }
    }
    if (c == '[') {
      j.t = Json::Arr;
      ++i;
      ws();
      if (s[i] == ']') { ++i; return j; }
      for (;;) {
        j.a.push_back(value());
        ws();
        if (s[i] == ',') { ++i; continue; }
        if (s[i] == ']') { ++i; return j; }
        fail("expected ',' or ']'");
      }
    }
    if (c == '"') { j.t = Json::Str; j.s = str(); return j; }
    if (lit("true")) { j.t = Json::Bool; j.b = true; return j; }
    if (lit("false")) { j.t = Json::Bool; return j; }
    if (lit("null")) return j;
    if (lit("NaN")) { j.t = Json::Num; j.n = NAN; return j; }
    if (lit("Infinity")) { j.t = Json::Num; j.n = INFINITY; return j; }
    if (lit("-Infinity")) { j.t = Json::Num; j.n = -INFINITY; return j; }
    char* end = nullptr;
    j.n = strtod(s.c_str() + i, &end);
    if (end == s.c_str() + i) fail("bad value");
    j.t = Json::Num;
    i = end - s.c_str();
    return j;
  }
};
}  // namespace

const Json* Json::get(const std::string& key) const {
  for (const auto& kv : o)
    if (kv.first == key) return &kv.second;
  return nullptr;
}

const Json& Json::at(const std::string& key) const {
  const Json* j = get(key);
  if (!j) throw std::runtime_error("JSON: missing key '" + key + "'");
  return *j;
}

double Json::num() const {
  if (t == Num) return n;
  if (t == Bool) return b ? 1.0 : 0.0;
  throw std::runtime_error("JSON: not a number");
}

Json Json::parse(const std::string& text) {
  Parser p(text);
  Json j = p.value();
  p.ws();
  if (p.i != text.size()) p.fail("trailing data");
  return j;
}

Json Json::load(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  try {
    return parse(ss.str());
  } catch (const std::exception& e) {
    throw std::runtime_error(path + ": " + e.what());
  }
}
