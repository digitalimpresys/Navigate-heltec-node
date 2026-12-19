// A web page on the boat's network (http://<address of the P4>/): position, speed, course, heading, heel, the
// LoRa boats and the AIS ships, with a small radar, refreshed every second from /api/state (JSON).
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nav.h"

static const char* TAG = "web";
static httpd_handle_t server = NULL;

static const char PAGE[] =
"<!doctype html><html lang=it><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>Navigate Core Basic</title><style>"
"body{margin:0;background:#0b1622;color:#e8f1f8;font-family:system-ui,sans-serif}"
"header{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:10px 14px}"
"h1{font-size:20px;margin:0 auto 0 0}.p{font-size:13px;border-radius:12px;padding:3px 10px;background:#55657a;color:#0b1622}"
".ok{background:#2ecc71}.w{background:#f5a623}"
"main{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:10px;padding:10px 14px}"
".t{background:#13263a;border:2px solid #24415e;border-radius:16px;padding:10px 12px}"
".t b{display:block;color:#7f97ad;font-size:13px;font-weight:600}.t span{font-size:30px}"
"#pos span{font-size:22px}#radar{grid-column:1/-1;display:flex;justify-content:center}"
"canvas{width:min(92vw,560px);height:min(92vw,560px)}"
"table{width:calc(100% - 28px);margin:0 14px 20px;border-collapse:collapse;font-size:15px}"
"th,td{text-align:left;padding:8px 6px;border-bottom:1px solid #24415e}th{color:#7f97ad;font-weight:600}"
".al{color:#e53935;font-weight:700}.ais{color:#3b82f6}.lora{color:#f08c00}"
"#mob{display:none;margin:0 14px;background:#7f1d1d;border:2px solid #e53935;border-radius:14px;padding:10px;font-size:20px}"
"#bar{display:flex;gap:8px;justify-content:center;margin:6px}#bar button{font-size:16px;border:0;border-radius:12px;padding:8px 16px;color:#e8f1f8;background:#13263a}"
"</style></head><body>"
"<header><h1>Navigate Core Basic</h1><span id=lora class=p>LoRa</span><span id=gps class=p>GPS</span>"
"<span id=imu class=p>Bussola</span><span id=ais class=p>AIS</span><span id=clk>--:--:-- UTC</span></header>"
"<div id=mob></div>"
"<main><div class=t><b>VELOCITA'</b><span id=sog>--</span></div><div class=t><b>ROTTA</b><span id=cog>--</span></div>"
"<div class=t><b>PRUA</b><span id=hdg>--</span></div><div class=t><b>SBANDAMENTO</b><span id=roll>--</span></div>"
"<div class=t id=pos style='grid-column:span 2'><b>POSIZIONE</b><span id=ll>--</span></div>"
"<div class=t id=wpt style='grid-column:span 2;display:none'><b>WAYPOINT</b><span id=wp>--</span></div>"
"<div id=radar><div><div id=bar><button id=bl>LoRa</button><button id=ba>AIS</button><button id=rm>-</button>"
"<span id=rg style='padding:8px'></span><button id=rp>+</button></div><canvas id=c width=560 height=560></canvas></div></div></main>"
"<table><thead><tr><th>Nome</th><th>Dist nm</th><th>Rlv</th><th>Vel kn</th><th>CPA nm</th><th>TCPA</th></tr></thead><tbody id=tb></tbody></table>"
"<script>"
"const R=[0.25,0.5,1,2,4,8,16];let ri=+(localStorage.ri||3),sl=localStorage.sl!='0',sa=localStorage.sa!='0',D=null;"
"const $=i=>document.getElementById(i);"
"function dm(v,lat){const h=lat?(v>=0?'N':'S'):(v>=0?'E':'W');v=Math.abs(v);const d=Math.floor(v),m=(v-d)*60;"
"return String(d).padStart(lat?2:3,'0')+'\\u00b0'+m.toFixed(3).padStart(6,'0')+\"' \"+h}"
"function pill(e,c,t){e.className='p '+c;e.textContent=t}"
"function btns(){$('bl').style.background=sl?'#f08c00':'#13263a';$('ba').style.background=sa?'#3b82f6':'#13263a';"
"$('rg').textContent=R[ri]+' nm';localStorage.ri=ri;localStorage.sl=sl?1:0;localStorage.sa=sa?1:0;draw()}"
"$('bl').onclick=()=>{sl=!sl;btns()};$('ba').onclick=()=>{sa=!sa;btns()};"
"$('rm').onclick=()=>{if(ri<6)ri++;btns()};$('rp').onclick=()=>{if(ri>0)ri--;btns()};"
"function tri(x,c,X,Y,a,s){a*=Math.PI/180;const S=Math.sin(a),C=Math.cos(a);x.fillStyle=c;x.beginPath();"
"x.moveTo(X+S*s,Y-C*s);x.lineTo(X-S*s*.6+C*s*.55,Y+C*s*.6+S*s*.55);x.lineTo(X-S*s*.6-C*s*.55,Y+C*s*.6-S*s*.55);x.fill()}"
"function draw(){const c=$('c'),x=c.getContext('2d'),W=c.width,cx=W/2,cy=W/2,r=W/2-24,rg=R[ri],k=r/rg;x.clearRect(0,0,W,W);"
"x.strokeStyle='#24415e';x.fillStyle='#7f97ad';x.font='14px system-ui';for(let i=1;i<=4;i++){x.lineWidth=i==4?3:1;x.beginPath();"
"x.arc(cx,cy,r*i/4,0,7);x.stroke();x.fillText((rg*i/4).toString(),cx+4,cy-r*i/4-4)}"
"x.beginPath();x.moveTo(cx-r,cy);x.lineTo(cx+r,cy);x.moveTo(cx,cy-r);x.lineTo(cx,cy+r);x.lineWidth=1;x.stroke();"
"x.fillStyle='#e53935';x.fillText('N',cx-5,14);if(!D||!D.fix)return;"
"const h=D.hdg*Math.PI/180;x.strokeStyle='#2ecc71';x.lineWidth=2;x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+Math.sin(h)*r,cy-Math.cos(h)*r);x.stroke();"
"tri(x,'#2ecc71',cx,cy,D.hdg,14);"
"for(const t of D.t){if(t.ais?!sa:!sl)continue;if(t.d>rg*1.05)continue;const b=t.b*Math.PI/180,X=cx+Math.sin(b)*t.d*k,Y=cy-Math.cos(b)*t.d*k;"
"const col=t.al?'#e53935':t.st?'#7f97ad':t.ais?'#3b82f6':'#f08c00';if(t.v>=.5&&!t.st){const a=t.c*Math.PI/180,l=t.v*.1*k;"
"x.strokeStyle=col;x.lineWidth=3;x.beginPath();x.moveTo(X,Y);x.lineTo(X+Math.sin(a)*l,Y-Math.cos(a)*l);x.stroke()}"
"tri(x,col,X,Y,t.c,t.ais?12:10);x.fillStyle='#e8f1f8';x.fillText(t.n,X+12,Y-6)}}"
"async function tick(){try{const r=await fetch('/api/state');D=await r.json();}catch(e){setTimeout(tick,2000);return}"
"pill($('lora'),D.modem?'ok':'',D.modem?'LoRa':'LoRa: nessun modem');pill($('gps'),D.fix?'ok':(D.gpsOn?'w':''),D.fix?'GPS '+D.sats+' sat':'GPS senza fix');"
"pill($('imu'),D.imu?(D.cal>=2?'ok':'w'):'',D.imu?'Bussola cal '+D.cal:'Bussola');pill($('ais'),D.aisUp?'ok':'',D.aisUp?'AIS':'AIS non collegato');"
"$('clk').textContent=D.utc||'--:--:-- UTC';$('sog').textContent=D.fix?D.sog.toFixed(1)+' kn':'--';"
"$('cog').textContent=D.fix&&D.cog>=0?String(Math.round(D.cog)%360).padStart(3,'0')+'\\u00b0':'--';"
"$('hdg').textContent=D.imu||D.fix?String(Math.round(D.hdg)%360).padStart(3,'0')+'\\u00b0':'--';"
"$('roll').textContent=D.imu?Math.abs(Math.round(D.roll))+'\\u00b0 '+(D.roll>.5?'dr':D.roll<-.5?'sx':''):'--';"
"$('ll').textContent=D.fix?dm(D.lat,1)+'  '+dm(D.lon,0):'--';"
"$('wpt').style.display=D.wp?'':'none';if(D.wp)$('wp').textContent='WP '+D.wp.i+'  '+String(Math.round(D.wp.b)).padStart(3,'0')+'\\u00b0  '+D.wp.d.toFixed(2)+' nm';"
"const m=$('mob');m.style.display=D.mob?'block':'none';if(D.mob)m.textContent='UOMO A MARE  '+String(Math.round(D.mob.b)).padStart(3,'0')+'\\u00b0  '+Math.round(D.mob.d*1852)+' m';"
"let h='';for(const t of D.t){if(!t.al&&(t.ais?!sa:!sl))continue;h+='<tr class='+(t.al?'al':'')+'><td class='+(t.ais?'ais':'lora')+'>'+(t.ais?'AIS ':'')+t.n.replace(/</g,'')+(t.st?' (vecchio)':'')+'</td>'"
"+'<td>'+(D.fix?t.d.toFixed(2):'-')+'</td><td>'+(D.fix?String(Math.round(t.b)%360).padStart(3,'0')+'\\u00b0':'-')+'</td><td>'+t.v.toFixed(1)+'</td>'"
"+'<td>'+(t.cpa!=null?t.cpa.toFixed(2):'-')+'</td><td>'+(t.tcpa!=null?Math.floor(t.tcpa/60)+':'+String(Math.floor(t.tcpa%60)).padStart(2,'0'):'-')+'</td></tr>'}"
"$('tb').innerHTML=h;draw();setTimeout(tick,1000)}"
"btns();tick();"
"</script></body></html>";

static esp_err_t page_get(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, PAGE, sizeof(PAGE) - 1);
}

static void json_str(char* out, size_t n, const char* s) {
  size_t k = 0;
  for(; *s && k + 2 < n; s++) if(*s != '"' && *s != '\\' && (unsigned char)*s >= 32) out[k++] = *s;
  out[k] = '\0';
}

static esp_err_t state_get(httpd_req_t* req) {
  static target_t t[MAX_TARGETS];
  static char buf[12288];
  nav_state_t s = nav_snapshot();
  net_state_t ns = net_state();
  int64_t now = esp_timer_get_time();
  bool imu = s.imuLastUs && now - s.imuLastUs < 3000000;
  bool gpsOn = s.gpsLastUs && now - s.gpsLastUs < 5000000;
  int n = traffic_copy(t, MAX_TARGETS);
  int k = snprintf(buf, sizeof(buf),
                   "{\"modem\":%s,\"fix\":%s,\"gpsOn\":%s,\"sats\":%d,\"lat\":%.6f,\"lon\":%.6f,\"sog\":%.2f,\"cog\":%.1f,"
                   "\"hdg\":%.1f,\"imu\":%s,\"cal\":%d,\"roll\":%.1f,\"aisUp\":%s,",
                   s.modemReady ? "true" : "false", s.gpsFix ? "true" : "false", gpsOn ? "true" : "false", s.sats, s.lat, s.lon,
                   s.sog, s.cog, nav_heading(), imu ? "true" : "false", s.imuCal, s.roll, ns.tcpUp ? "true" : "false");
  if(s.utcValid) k += snprintf(buf + k, sizeof(buf) - k, "\"utc\":\"%02d:%02d:%02d UTC\",", s.utcH, s.utcM, s.utcS);
  if(s.gpsFix && g_mob.active)
    k += snprintf(buf + k, sizeof(buf) - k, "\"mob\":{\"b\":%.1f,\"d\":%.4f},", nav_bearing(s.lat, s.lon, g_mob.lat, g_mob.lon),
                  nav_dist_nm(s.lat, s.lon, g_mob.lat, g_mob.lon));
  if(s.gpsFix && g_route.active >= 0 && g_route.active < g_route.n) {
    const route_pt_t* w = &g_route.p[g_route.active];
    k += snprintf(buf + k, sizeof(buf) - k, "\"wp\":{\"i\":%d,\"b\":%.1f,\"d\":%.3f},", g_route.active + 1,
                  nav_bearing(s.lat, s.lon, w->lat, w->lon), nav_dist_nm(s.lat, s.lon, w->lat, w->lon));
  }
  k += snprintf(buf + k, sizeof(buf) - k, "\"t\":[");
  for(int i = 0; i < n && k < (int)sizeof(buf) - 300; i++) {
    char name[NAV_NAME_LEN * 2];
    json_str(name, sizeof(name), t[i].name);
    k += snprintf(buf + k, sizeof(buf) - k,
                  "%s{\"n\":\"%s\",\"ais\":%s,\"d\":%.3f,\"b\":%.1f,\"v\":%.1f,\"c\":%.1f,\"al\":%s,\"st\":%s",
                  i ? "," : "", name, t[i].ais ? "true" : "false", t[i].distNm, t[i].brg, t[i].sog, t[i].cog,
                  t[i].alarm && !t[i].muted ? "true" : "false", t[i].stale ? "true" : "false");
    if(t[i].cpaValid) k += snprintf(buf + k, sizeof(buf) - k, ",\"cpa\":%.3f,\"tcpa\":%.0f", t[i].cpaNm, t[i].tcpaS);
    k += snprintf(buf + k, sizeof(buf) - k, "}");
  }
  k += snprintf(buf + k, sizeof(buf) - k, "]}");
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, k);
}

void web_start(void) {
  if(server) return;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.stack_size = 8192;
  if(httpd_start(&server, &cfg) != ESP_OK) {
    ESP_LOGE(TAG, "web server did not start");
    return;
  }
  httpd_uri_t page = {.uri = "/", .method = HTTP_GET, .handler = page_get};
  httpd_uri_t state = {.uri = "/api/state", .method = HTTP_GET, .handler = state_get};
  httpd_register_uri_handler(server, &page);
  httpd_register_uri_handler(server, &state);
  ESP_LOGI(TAG, "web page on port 80");
}
