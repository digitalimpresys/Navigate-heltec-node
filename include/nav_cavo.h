// Collegamento via cavo USB: le stesse domande e risposte della WiFi (/api/state, /api/messages, ...)
// passano anche sulla seriale, cosi' un tablet Android attaccato col cavo usa il nodo senza WiFi.
// Il file e' uguale nel firmware della Heltec e in quello del T-Deck.
//
// Come si usa: il server web si dichiara NavWebServer invece di WebServer. Le route registrate con on()
// valgono per tutte e due le strade, e i gestori restano quelli di prima: server.arg(), server.send()
// e gli altri, quando la domanda arriva dal cavo, leggono e scrivono sulla seriale.
// Nel ciclo che legge la seriale: se arriva il byte 0x01 a inizio riga, chiamare cavoRequest().
//
// Protocollo (righe di testo, poi i byte indicati):
//   app -> nodo  \x01NAQ <id> <GET|POST> <percorso[?query]> <lunghezza corpo>\n<corpo>
//   nodo -> app  \x01NAV <id> <codice> <tipo>\n             inizio della risposta
//                \x01NAD <id> <n>\n<n byte>                  un pezzo della risposta (anche piu' d'uno)
//                \x01NAE <id>\n                              fine della risposta
// Ogni pezzo parte con una sola write, quindi le scritte di controllo (Serial.printf) non lo spezzano:
// l'app scarta tutto quello che non e' dentro un pezzo.
#pragma once
#include <Arduino.h>
#include <WebServer.h>
#include <vector>

static const size_t CAVO_MAX_BODY = 48 * 1024;
static const size_t CAVO_CHUNK = 1024;

// Ultima domanda arrivata dal cavo (per la pagina di stato) e quante in tutto
static unsigned long cavoLastMs = 0;
static unsigned long cavoRequests = 0;

class NavWebServer : public WebServer {
public:
  using WebServer::WebServer;

  void on(const char* path, HTTPMethod method, THandlerFunction fn) {
    WebServer::on(path, method, fn);
    routes.push_back({String(path), method, fn});
  }
  void onNotFound(THandlerFunction fn) { WebServer::onNotFound(fn); notFound = fn; }

  // --- Quello che usano i gestori: dalla WiFi come sempre, dal cavo con la domanda arrivata li' ---
  String arg(const String& name) {
    if(!cable) return WebServer::arg(name);
    if(name == "plain") return body;
    for(const auto& a : qargs) if(a.first == name) return a.second;
    return String();
  }
  bool hasArg(const String& name) {
    if(!cable) return WebServer::hasArg(name);
    if(name == "plain") return body.length() > 0;
    for(const auto& a : qargs) if(a.first == name) return true;
    return false;
  }
  String uri() { return cable ? path : WebServer::uri(); }
  void sendHeader(const String& n, const String& v, bool first = false) { if(!cable) WebServer::sendHeader(n, v, first); }
  void setContentLength(const size_t len) { if(!cable) WebServer::setContentLength(len); }

  void send(int code, const char* type = NULL, const String& content = String("")) {
    if(!cable) { WebServer::send(code, type, content); return; }
    head(code, type ? type : "text/html");
    data((const uint8_t*)content.c_str(), content.length());
  }
  void send(int code, const String& type, const String& content) { send(code, type.c_str(), content); }
  void send(int code, const char* type, const char* content) {
    if(!cable) { WebServer::send(code, type, content); return; }
    head(code, type);
    data((const uint8_t*)content, strlen(content));
  }
  void send_P(int code, PGM_P type, PGM_P content, size_t len) {
    if(!cable) { WebServer::send_P(code, type, content, len); return; }
    head(code, type);
    data((const uint8_t*)content, len);
  }
  void sendContent(const String& s) { if(!cable) { WebServer::sendContent(s); return; } data((const uint8_t*)s.c_str(), s.length()); }
  void sendContent(const char* p, size_t n) { if(!cable) { WebServer::sendContent(p, n); return; } data((const uint8_t*)p, n); }
  template<typename T> size_t streamFile(T& file, const String& type, const int code = 200) {
    if(!cable) return WebServer::streamFile(file, type, code);
    head(code, type.c_str());
    uint8_t buf[CAVO_CHUNK];
    size_t total = 0;
    while(file.available()) {
      int n = file.read(buf, sizeof(buf));
      if(n <= 0) break;
      data(buf, n);
      total += n;
    }
    return total;
  }

  // Una domanda dal cavo: lo 0x01 iniziale e' gia' stato letto. Legge il resto e risponde.
  void cavoRequest(Stream& s) {
    String line = readLine(s);
    // NAQ <id> <metodo> <percorso> <lunghezza>
    if(!line.startsWith("NAQ ")) return;
    int a = 4, b = line.indexOf(' ', a);
    if(b < 0) return;
    uint32_t id = strtoul(line.substring(a, b).c_str(), nullptr, 10);
    a = b + 1; b = line.indexOf(' ', a);
    if(b < 0) return;
    String method = line.substring(a, b);
    a = b + 1; b = line.indexOf(' ', a);
    if(b < 0) return;
    String target = line.substring(a, b);
    size_t len = strtoul(line.substring(b + 1).c_str(), nullptr, 10);

    port = &s;
    reqId = id;
    started = false;
    body = "";
    qargs.clear();
    if(len > CAVO_MAX_BODY) { skip(s, len); cable = true; head(413, "application/json"); data((const uint8_t*)"{\"ok\":false}", 12); finish(); return; }
    if(len) {
      body.reserve(len);
      unsigned long t0 = millis();
      while(body.length() < len && millis() - t0 < 3000) {
        while(s.available() && body.length() < len) body += (char)s.read();
        if(body.length() < len) delay(1);
      }
      if(body.length() < len) return;   // corpo arrivato a meta': l'app riprovera'
    }
    int q = target.indexOf('?');
    path = q < 0 ? target : target.substring(0, q);
    if(q >= 0) parseQuery(target.substring(q + 1));
    HTTPMethod m = method == "POST" ? HTTP_POST : HTTP_GET;

    cavoLastMs = millis();
    cavoRequests++;
    cable = true;
    THandlerFunction fn = nullptr;
    for(const auto& r : routes) if(r.path == path && (r.method == m || r.method == HTTP_ANY)) { fn = r.fn; break; }
    // La pagina e lo zip della scatola nera restano solo per la WiFi (lo zip scrive direttamente sul socket)
    if(path == "/" || path == "/api/log.zip") fn = nullptr;
    else if(!fn && m == HTTP_GET && notFound) fn = notFound;
    if(fn) fn();
    if(!started) { head(404, "text/plain"); data((const uint8_t*)"Not found", 9); }
    finish();
  }

private:
  struct Route { String path; HTTPMethod method; THandlerFunction fn; };
  std::vector<Route> routes;
  THandlerFunction notFound = nullptr;
  bool cable = false;
  bool started = false;
  uint32_t reqId = 0;
  Stream* port = nullptr;
  String path, body;
  std::vector<std::pair<String, String>> qargs;

  static String readLine(Stream& s) {
    String l;
    unsigned long t0 = millis();
    while(millis() - t0 < 500) {
      if(!s.available()) { delay(1); continue; }
      char c = s.read();
      if(c == '\n') break;
      if(c != '\r' && l.length() < 300) l += c;
    }
    return l;
  }
  static void skip(Stream& s, size_t n) {
    unsigned long t0 = millis();
    while(n && millis() - t0 < 3000) { if(s.available()) { s.read(); n--; } else delay(1); }
  }
  static String decode(const String& in) {
    String out;
    for(size_t i = 0; i < in.length(); i++) {
      char c = in[i];
      if(c == '+') out += ' ';
      else if(c == '%' && i + 2 < in.length()) { out += (char)strtol(in.substring(i + 1, i + 3).c_str(), nullptr, 16); i += 2; }
      else out += c;
    }
    return out;
  }
  void parseQuery(const String& q) {
    int start = 0;
    while(start < (int)q.length()) {
      int amp = q.indexOf('&', start);
      if(amp < 0) amp = q.length();
      String kv = q.substring(start, amp);
      int eq = kv.indexOf('=');
      if(eq < 0) qargs.push_back({decode(kv), String()});
      else qargs.push_back({decode(kv.substring(0, eq)), decode(kv.substring(eq + 1))});
      start = amp + 1;
    }
  }
  void head(int code, const char* type) {
    if(started) return;
    started = true;
    char h[96];
    int n = snprintf(h, sizeof(h), "\x01NAV %lu %d %s\n", (unsigned long)reqId, code, type ? type : "");
    port->write((const uint8_t*)h, n);
  }
  void data(const uint8_t* p, size_t n) {
    if(!started) head(200, "application/json");
    static uint8_t frame[CAVO_CHUNK + 32];
    while(n) {
      size_t k = n > CAVO_CHUNK ? CAVO_CHUNK : n;
      int h = snprintf((char*)frame, 32, "\x01NAD %lu %u\n", (unsigned long)reqId, (unsigned)k);
      memcpy(frame + h, p, k);
      port->write(frame, h + k);
      p += k; n -= k;
    }
  }
  void finish() {
    char e[32];
    int n = snprintf(e, sizeof(e), "\x01NAE %lu\n", (unsigned long)reqId);
    port->write((const uint8_t*)e, n);
    port->flush();
    cable = false;
  }
};
