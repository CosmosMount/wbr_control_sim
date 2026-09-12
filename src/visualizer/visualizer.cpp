#include "wbr_control/visualizer.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <vector>

#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace wbr_control
{
namespace
{

const char* page()
{
    return R"HTML(<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>WBR control observer</title><style>
:root{color-scheme:dark;--bg:#111418;--panel:#181d23;--grid:#303844;--text:#e7edf5;--muted:#9aa7b7;--a:#5eead4;--b:#fbbf24;--c:#93c5fd;--d:#f472b6}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:13px/1.4 system-ui,sans-serif}header{height:44px;display:flex;gap:18px;align-items:center;padding:0 14px;border-bottom:1px solid #27303a;background:#0e1115;position:sticky;top:0}h1{font-size:15px;margin:0}.status{color:var(--muted)}main{display:grid;grid-template-columns:repeat(2,minmax(360px,1fr));gap:10px;padding:10px}section{background:var(--panel);border:1px solid #27303a;border-radius:8px;min-width:0}h2{font-size:13px;margin:0;padding:9px 10px;border-bottom:1px solid #27303a}canvas{display:block;width:100%;height:220px}.readout{display:flex;flex-wrap:wrap;gap:8px;padding:8px 10px;color:var(--muted);font-variant-numeric:tabular-nums}.a{color:var(--a)}.b{color:var(--b)}.c{color:var(--c)}.d{color:var(--d)}@media(max-width:820px){main{grid-template-columns:1fr}}
</style></head><body><header><h1>WBR control observer</h1><span class="status" id="status">connecting...</span><span class="status" id="time"></span></header><main id="grid"></main><script>
const groups=[
{id:'att',title:'Attitude',series:[['pitch','pitch','a'],['l_alpha','left alpha','b'],['r_alpha','right alpha','c'],['gyro_p','gyro p','d']]},
{id:'cmd',title:'Command / Odometry',series:[['cmd_x','cmd x','a'],['x','odom x','b'],['cmd_v','cmd v','c'],['v','odom v','d']]},
{id:'leg',title:'Leg Geometry',series:[['l_len','left len','a'],['r_len','right len','b'],['l_phi','left phi','c'],['r_phi','right phi','d']]},
{id:'spring',title:'Gas Spring / Contact',series:[['l_fs','left Fs','a'],['r_fs','right Fs','b'],['l_n','left N','c'],['r_n','right N','d']]},
{id:'contact_si',title:'Contact estimate / SI derivative (shadow)',series:[['l_n','left legacy','a'],['r_n','right legacy','b'],['l_n_corrected','left SI','c'],['r_n_corrected','right SI','d']]},
{id:'allocation',title:'Requested / Feasible Axial Force',series:[['Tl0','left requested','a'],['Tr0','right requested','b'],['applied_l_force','left feasible','c'],['applied_r_force','right feasible','d']]},
{id:'force',title:'Virtual Force / Wheel Torque',series:[['Tl0','left F','a'],['Tr0','right F','b'],['Twl','left Tw','c'],['Twr','right Tw','d']]},
{id:'leso',title:'LESO Acceleration Disturbance',series:[['leso_h','height m/s^2','a'],['leso_roll','roll rad/s^2','b']]},
{id:'mpc',title:'MPC Solver',series:[['mpc_solve_us','solve us','a'],['mpc_iterations','iterations','b']]},
{id:'mpc_force',title:'Support Candidate (total vertical force, N)',series:[['mpc_left','left','a'],['mpc_right','right','b']]},
{id:'mpc_residual',title:'MPC Residuals / Activation',series:[['mpc_primal','primal','a'],['mpc_dual','dual','b'],['support_blend','blend','c'],['support_rate_override','hard-bound override','d']]},
{id:'motor',title:'Motor Torque',series:[['m0','ljoint1','a'],['m1','ljoint4','b'],['m3','rjoint1','c'],['m4','rjoint4','d']]}
];const colors={a:'#5eead4',b:'#fbbf24',c:'#93c5fd',d:'#f472b6'},N=420,data=[],grid=document.getElementById('grid');
for(const g of groups){const s=document.createElement('section');s.innerHTML=`<h2>${g.title}</h2><canvas></canvas><div class="readout"></div>`;grid.appendChild(s);g.canvas=s.querySelector('canvas');g.ctx=g.canvas.getContext('2d');g.readout=s.querySelector('.readout')}
function number(o,k){return Number(o[k]??0)}function resize(c){const r=c.getBoundingClientRect(),d=devicePixelRatio||1;c.width=Math.max(1,r.width*d);c.height=Math.max(1,r.height*d)}
function draw(g){const c=g.canvas,ctx=g.ctx;resize(c);const w=c.width,h=c.height,p=30;ctx.clearRect(0,0,w,h);ctx.strokeStyle='#303844';for(let i=0;i<5;i++){const y=p+(h-2*p)*i/4;ctx.beginPath();ctx.moveTo(p,y);ctx.lineTo(w-8,y);ctx.stroke()}let v=[];for(const [k] of g.series)for(const d of data)v.push(number(d,k));let lo=Math.min(...v,0),hi=Math.max(...v,0);if(!isFinite(lo)||hi-lo<1e-6){lo=-1;hi=1}const pad=(hi-lo)*.08;lo-=pad;hi+=pad;ctx.fillStyle='#9aa7b7';ctx.font=`${11*(devicePixelRatio||1)}px system-ui`;ctx.fillText(hi.toFixed(2),4,p);ctx.fillText(lo.toFixed(2),4,h-p);for(const [k,,cl] of g.series){ctx.strokeStyle=colors[cl];ctx.lineWidth=2*(devicePixelRatio||1);ctx.beginPath();data.forEach((d,i)=>{const x=p+(w-p-8)*i/Math.max(1,N-1),y=h-p-(number(d,k)-lo)*(h-2*p)/(hi-lo);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke()}g.readout.innerHTML=g.series.map(([k,l,cl])=>`<span class="${cl}">${l}: ${number(data.at(-1)||{},k).toFixed(4)}</span>`).join(' · ')}
function redraw(){for(const g of groups)draw(g)}addEventListener('resize',redraw);const statusEl=document.getElementById('status'),timeEl=document.getElementById('time'),es=new EventSource('/events');es.onopen=()=>statusEl.textContent='live';es.onerror=()=>statusEl.textContent='disconnected';es.onmessage=e=>{const o=JSON.parse(e.data);data.push(o);while(data.length>N)data.shift();timeEl.textContent=`t=${Number(o.time||0).toFixed(3)} fsm=${o.fsm} move=${o.cmd_move} valid=${o.data_valid} wheel_obs=${o.wheel_observation} mpc=${o.mpc_status} active=${o.support_active}`;redraw()};
</script></body></html>)HTML";
}

void nonblocking(int fd)
{
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

bool send_text(int fd, const std::string& value)
{
    const ssize_t result = send(fd, value.data(), value.size(), MSG_NOSIGNAL);
    return result >= 0 || errno == EAGAIN || errno == EWOULDBLOCK;
}

std::string json(const telemetry& t)
{
    char buffer[4096];
    std::snprintf(buffer, sizeof(buffer),
                  "{\"time\":%.6f,\"pitch\":%.6f,\"gyro_p\":%.6f,\"x\":%.6f,\"v\":%.6f,\"az\":%.6f,"
                  "\"cmd_x\":%.6f,\"cmd_v\":%.6f,\"cmd_len\":%.6f,"
                  "\"l_len\":%.6f,\"r_len\":%.6f,\"l_alpha\":%.6f,\"r_alpha\":%.6f,"
                  "\"l_phi\":%.6f,\"r_phi\":%.6f,\"l_n\":%.6f,\"r_n\":%.6f,\"n_total\":%.6f,"
                  "\"l_fs\":%.6f,\"r_fs\":%.6f,\"Tl0\":%.6f,\"Tr0\":%.6f,\"Twl\":%.6f,\"Twr\":%.6f,"
                  "\"m0\":%.6f,\"m1\":%.6f,\"m3\":%.6f,\"m4\":%.6f,\"fsm\":%u,\"cmd_move\":%d}",
                  t.time, t.pitch, t.gyro_p, t.x, t.v, t.az, t.cmd_x, t.cmd_v, t.cmd_len,
                  t.l_len, t.r_len, t.l_alpha, t.r_alpha, t.l_phi, t.r_phi, t.l_n, t.r_n, t.n_total,
                  t.l_fs, t.r_fs, t.Tl0, t.Tr0, t.Twl, t.Twr, t.motor_tau[0], t.motor_tau[1],
                  t.motor_tau[3], t.motor_tau[4], static_cast<unsigned>(t.fsm), t.cmd_move ? 1 : 0);
    char diagnostics[1536];
    std::snprintf(diagnostics, sizeof(diagnostics),
                  ",\"data_valid\":%d,\"wheel_observation\":%d,\"velocity_variance\":%.6f,"
                  "\"cmd_a\":%.6f,\"l_n_corrected\":%.6f,\"r_n_corrected\":%.6f,"
                  "\"applied_l_force\":%.6f,\"applied_r_force\":%.6f,"
                  "\"leso_h\":%.6f,\"leso_roll\":%.6f,\"mpc_left\":%.6f,\"mpc_right\":%.6f,"
                  "\"mpc_status\":%u,\"mpc_iterations\":%d,\"mpc_solve_us\":%.3f,"
                  "\"mpc_primal\":%.6f,\"mpc_dual\":%.6f,\"support_active\":%d,\"support_blend\":%.6f,\"support_rate_override\":%d}",
                  t.data_valid ? 1 : 0, t.wheel_observation ? 1 : 0, t.velocity_variance, t.cmd_a,
                  t.l_n_corrected, t.r_n_corrected, t.applied_l_force, t.applied_r_force,
                  t.support.disturbance[0], t.support.disturbance[1], t.support.force[0], t.support.force[1],
                  static_cast<unsigned>(t.support.status), t.support.iterations, t.support.solve_us,
                  t.support.primal, t.support.dual, t.support.applied ? 1 : 0, t.support.blend,
                  t.support.rate_override ? 1 : 0);
    std::string result(buffer);
    result.pop_back();
    return result + diagnostics;
}

}  // namespace

visualizer::~visualizer()
{
    stop();
}

bool visualizer::start(int first_port, int last_port)
{
    if (running_.exchange(true)) return false;
    first_port_ = first_port;
    last_port_ = last_port;
    thread_ = std::thread([this] { serve(); });
    return true;
}

void visualizer::publish(const telemetry& sample)
{
    std::lock_guard<std::mutex> lock(mutex_);
    latest_event_ = "data: " + json(sample) + "\n\n";
    event_pending_ = true;
}

void visualizer::stop()
{
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
}

int visualizer::port() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return port_;
}

void visualizer::serve()
{
    const int server = socket(AF_INET, SOCK_STREAM, 0);
    if (server < 0)
    {
        std::fprintf(stderr, "visualizer: socket failed: %s\n", std::strerror(errno));
        running_ = false;
        return;
    }
    int reuse = 1;
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    int selected = 0;
    for (int candidate = first_port_; candidate <= last_port_; ++candidate)
    {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(static_cast<std::uint16_t>(candidate));
        if (bind(server, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0)
        {
            selected = candidate;
            break;
        }
    }
    if (selected == 0 || listen(server, 8) < 0)
    {
        std::fprintf(stderr, "visualizer: failed to listen on localhost:%d-%d\n", first_port_, last_port_);
        close(server);
        running_ = false;
        return;
    }
    nonblocking(server);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        server_fd_ = server;
        port_ = selected;
    }
    std::printf("visualizer: http://localhost:%d\n", selected);

    std::vector<int> clients;
    while (running_.load())
    {
        for (;;)
        {
            const int client = accept(server, nullptr, nullptr);
            if (client < 0) break;
            nonblocking(client);
            char request[1024]{};
            const ssize_t count = recv(client, request, sizeof(request) - 1, 0);
            if (count <= 0)
            {
                close(client);
                continue;
            }
            if (std::strncmp(request, "GET /events", 11) == 0)
            {
                const std::string header = "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\n"
                                           "Cache-Control: no-cache\r\nConnection: keep-alive\r\n"
                                           "Access-Control-Allow-Origin: *\r\n\r\n";
                if (send_text(client, header)) clients.push_back(client); else close(client);
            }
            else
            {
                const std::string body = page();
                const std::string header = "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
                                           "Content-Length: " + std::to_string(body.size()) + "\r\n\r\n";
                send_text(client, header + body);
                close(client);
            }
        }

        std::string event;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (event_pending_)
            {
                event = latest_event_;
                event_pending_ = false;
            }
        }
        if (!event.empty())
        {
            for (auto it = clients.begin(); it != clients.end();)
            {
                if (send_text(*it, event)) ++it;
                else { close(*it); it = clients.erase(it); }
            }
        }
        usleep(20000);
    }
    for (const int client : clients) close(client);
    close(server);
    std::lock_guard<std::mutex> lock(mutex_);
    server_fd_ = -1;
}

}  // namespace wbr_control
