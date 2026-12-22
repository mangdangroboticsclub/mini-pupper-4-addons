/* web.c - the page (index.html) and its JSON API. Every endpoint is a GET with query parameters, so it also works
 * from a browser bar or curl:  http://192.168.4.1/api/dance?i=2                                                     */
#include "web.h"
#include "motion.h"
#include "moves.h"
#include "arm.h"
#include "servos.h"
#include "net.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"

#define TAG "WEB"

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

/* ---- query helpers ---- */
static char s_q[512];
static int q_load(httpd_req_t *r) { s_q[0] = 0; return httpd_req_get_url_query_str(r, s_q, sizeof s_q) == ESP_OK; }
static int q_str(const char *k, char *out, size_t n) { return httpd_query_key_value(s_q, k, out, n) == ESP_OK; }
static float q_f(const char *k, float def) { char v[24]; return q_str(k, v, sizeof v) ? strtof(v, NULL) : def; }
static int q_i(const char *k, int def) { char v[24]; return q_str(k, v, sizeof v) ? atoi(v) : def; }
static int q_has(const char *k) { char v[24]; return q_str(k, v, sizeof v); }

static esp_err_t send_json(httpd_req_t *r, const char *s)
{
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, s);
}
static esp_err_t ok(httpd_req_t *r) { return send_json(r, "{\"ok\":true}"); }
static esp_err_t err_json(httpd_req_t *r, int e)
{
    char b[96];
    snprintf(b, sizeof b, "{\"ok\":%s,\"err\":%d,\"why\":\"%s\"}", e ? "false" : "true", e, arm6_err_text(e));
    return send_json(r, b);
}

/* %xx and + in a query value */
static void urldecode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && s[1] && s[2]) {
            char h[3] = { s[1], s[2], 0 };
            *o++ = (char)strtol(h, NULL, 16); s += 2;
        } else *o++ = *s;
    }
    *o = 0;
}
/* a string safe inside JSON quotes */
static void json_str(const char *in, char *out, size_t n)
{
    size_t o = 0;
    for (; *in && o + 2 < n; in++) { if (*in == '"' || *in == '\\') out[o++] = '\\'; out[o++] = (unsigned char)*in < 32 ? ' ' : *in; }
    out[o] = 0;
}

/* ---- / ---- */
static esp_err_t h_index(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, index_html_start, index_html_end - index_html_start - 1);
}

/* ---- /api/state ---- */
static char s_js[6144];
#define J(...) do { n += snprintf(s_js + n, sizeof s_js - n, __VA_ARGS__); if (n >= (int)sizeof s_js) n = sizeof s_js - 1; } while (0)
static void jarr6(int *pn, const char *k, const int16_t *v, float div)
{
    int n = *pn;
    J("\"%s\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],", k, v[0] / div, v[1] / div, v[2] / div, v[3] / div, v[4] / div, v[5] / div);
    *pn = n;
}

static esp_err_t h_state(httpd_req_t *r)
{
    q_load(r);
    motion_state_t m;
    motion_get(&m);
    arm_status_t a;
    arm_status(&a);
    int n = 0;
    J("{\"t\":%lu,\"ssid\":\"%s\",\"clients\":%d,", (unsigned long)(esp_timer_get_time() / 1000), net_ssid(), net_clients());
    {
        char rs[70]; json_str(net_router_ssid(), rs, sizeof rs);
        J("\"router\":{\"ssid\":\"%s\",\"ip\":\"%s\",\"ch\":%d},", rs, net_router_ip(), net_channel());
    }
    J("\"mode\":%d,\"mode_name\":\"%s\",\"v\":[%.0f,%.0f,%.2f],\"stepping\":%d,\"height\":%.0f,", m.mode, m.mode_name,
      m.vx, m.vy, m.wz, m.stepping, m.height);
    J("\"body\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],", m.body.x, m.body.y, m.body.z, m.body.roll, m.body.pitch, m.body.yaw);
    J("\"dance\":%d,\"dance_t\":%.2f,\"dance_len\":%.2f,\"anim\":%d,", m.dance, m.dance_t, m.dance_len, m.arm_anim);
    J("\"pick\":%d,\"pick_text\":\"%s\",\"obj\":[%.0f,%.0f],\"spot\":[%.0f,%.0f,%.0f],\"grip_meas\":%.1f,\"holding\":%d,"
      "\"pick_err\":\"%s\",", m.pick, m.pick_text, m.obj_x, m.obj_y, m.spot_x, m.spot_y, m.spot_z, m.grip_meas, m.holding,
      m.pick_err ? arm6_err_text(m.pick_err) : "");
    J("\"show\":%d,\"show_text\":\"%s\",\"show_idx\":%d,", m.show, m.show_text ? m.show_text : "", m.show_idx);
    J("\"squeeze\":%d,", motion_squeeze());
    J("\"odo\":[%.0f,%.0f,%.3f],\"odo_k\":[%.2f,%.2f],", m.odo_x, m.odo_y, m.odo_th, m.fwd_k, m.turn_k);
    /* the arm */
    const arm6_pose_t *tg = arm_target();
    J("\"arm\":{\"online\":%d,\"paired\":%d,\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"rtt\":%.2f,\"rtt_min\":%.2f,"
      "\"rtt_max\":%.2f,\"tx\":%lu,\"tx_fail\":%lu,\"states\":%lu,\"rx_ok\":%u,\"rx_lost\":%u,\"rssi_arm\":%d,"
      "\"rssi_dog\":%d,\"age\":%lu,", a.online, a.paired, a.mac[0], a.mac[1], a.mac[2], a.mac[3], a.mac[4], a.mac[5],
      a.rtt_ms, a.rtt_min_ms, a.rtt_max_ms, (unsigned long)a.tx, (unsigned long)a.tx_fail, (unsigned long)a.states,
      a.arm_rx_ok, a.arm_rx_lost, a.st.rssi, a.rssi_dog, (unsigned long)(a.age_ms > 99999 ? 99999 : a.age_ms));
    J("\"mode\":%d,\"cal\":%d,\"fault\":%d,\"fault_motor\":%d,\"boards\":%d,\"limit\":\"%s\",", a.st.mode, a.st.calibrated,
      a.st.fault, a.st.fault_motor, a.st.boards_ok, a.st.limit_err ? arm6_err_text(a.st.limit_err) : "");
    jarr6(&n, "meas", a.st.meas, 100.0f);
    jarr6(&n, "cmd", a.st.cmd_pose, 100.0f);
    jarr6(&n, "motor", a.st.motor, 10.0f);
    jarr6(&n, "mA", a.st.mA, 1.0f);
    J("\"temp\":[%d,%d,%d,%d,%d,%d],", a.st.tempC[0], a.st.tempC[1], a.st.tempC[2], a.st.tempC[3], a.st.tempC[4], a.st.tempC[5]);
    J("\"target\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],", tg->yaw, tg->sh, tg->flex, tg->roll, tg->pitch, tg->grip);
    J("\"calib\":{\"valid\":%d,\"map\":[%d,%d,%d,%d,%d,%d],\"sign\":[%d,%d,%d,%d,%d,%d],"
      "\"zero\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],\"cur\":%d,\"grip\":%d,\"speed\":%d}},",
      a.cal_valid, a.cal.map[0], a.cal.map[1], a.cal.map[2], a.cal.map[3], a.cal.map[4], a.cal.map[5],
      a.cal.sign[0], a.cal.sign[1], a.cal.sign[2], a.cal.sign[3], a.cal.sign[4], a.cal.sign[5],
      a.cal.zero[0] / 10.0f, a.cal.zero[1] / 10.0f, a.cal.zero[2] / 10.0f, a.cal.zero[3] / 10.0f, a.cal.zero[4] / 10.0f,
      a.cal.zero[5] / 10.0f, a.cal.cur_mA, a.cal.grip_mA, a.cal.speed_pct);
    /* the dog's servos (servo studio asks for them) */
    if (q_has("s")) {
        J("\"servos\":[");
        for (int i = 1; i <= 12; i++)
            J("[%.1f,%.1f,%.1f,%.1f,%d,%.0f]%s", servos_cmd_ik_deg(i), servos_meas_ik_deg(i), servos_offset(i),
              servos_meas_raw_deg(i), servos_meas_mA(i), servos_meas_tempC(i), i < 12 ? "," : "");
        J("],\"scale\":%.1f,", servos_scale_deg());
    }
    if (n > 0 && s_js[n - 1] == ',') n--;
    J("}");
    return send_json(r, s_js);
}

/* ---- /api/moves: the lists for the page ---- */
static esp_err_t h_moves(httpd_req_t *r)
{
    int n = 0;
    J("{\"dances\":[");
    for (int i = 0; i < N_DANCES; i++) J("{\"name\":\"%s\",\"desc\":\"%s\",\"len\":%.1f}%s", DANCES[i].name, DANCES[i].desc,
                                          DANCES[i].k[DANCES[i].n - 1].t_ms / 1000.0f, i < N_DANCES - 1 ? "," : "");
    J("],\"shows\":[");
    for (int i = 0; i < N_SHOWS; i++) J("{\"name\":\"%s\",\"desc\":\"%s\"}%s", SHOWS[i].name, SHOWS[i].desc, i < N_SHOWS - 1 ? "," : "");
    J("],\"anims\":[");
    for (int i = 0; i < N_ARM_ANIMS; i++) J("{\"name\":\"%s\",\"desc\":\"%s\"}%s", ARM_ANIMS[i].name, ARM_ANIMS[i].desc,
                                             i < N_ARM_ANIMS - 1 ? "," : "");
    J("]}");
    return send_json(r, s_js);
}

/* ---- the dog ---- */
static esp_err_t h_joy(httpd_req_t *r)
{
    q_load(r);
    motion_joy(q_f("vx", 0), q_f("vy", 0), q_f("wz", 0));
    return ok(r);
}

static esp_err_t h_mode(httpd_req_t *r)
{
    q_load(r);
    char m[16] = "";
    q_str("m", m, sizeof m);
    if (!strcmp(m, "stand")) motion_stand();
    else if (!strcmp(m, "walk")) motion_walk(1);
    else if (!strcmp(m, "walkoff")) motion_walk(0);
    else if (!strcmp(m, "limp")) motion_limp();
    else if (!strcmp(m, "studio")) motion_studio(1);
    else if (!strcmp(m, "studiooff")) motion_studio(0);
    else return send_json(r, "{\"ok\":false,\"why\":\"unknown mode\"}");
    return ok(r);
}

static esp_err_t h_height(httpd_req_t *r) { q_load(r); motion_set_height(q_f("h", 70)); return ok(r); }

static esp_err_t h_body(httpd_req_t *r)
{
    q_load(r);
    body_pose_t b = { q_f("x", 0), q_f("y", 0), q_f("z", 0), q_f("r", 0), q_f("p", 0), q_f("w", 0) };
    motion_set_body(&b);
    return ok(r);
}

/* a move asked for on the page switches the arm on (it powers up limp; STOP leaves it holding) */
static void arm_wake(void)
{
    arm_status_t a;
    arm_status(&a);
    if (a.online && a.st.calibrated && a.st.mode != PA_M_FOLLOW) arm_cmd(PA_C_ENABLE, 0, 0, 0);
}

static esp_err_t h_dance(httpd_req_t *r) { q_load(r); const int i = q_i("i", -1); if (i >= 0) arm_wake(); motion_dance(i); return ok(r); }
static esp_err_t h_anim(httpd_req_t *r) { q_load(r); const int i = q_i("i", -1); if (i >= 0) arm_wake(); motion_arm_anim(i); return ok(r); }

/* ---- the arm ---- */
static esp_err_t h_arm(httpd_req_t *r)
{
    q_load(r);
    const arm6_pose_t *t = arm_target();
    arm6_pose_t p = { q_f("yaw", t->yaw), q_f("sh", t->sh), q_f("flex", t->flex), q_f("roll", t->roll),
                      q_f("pitch", t->pitch), q_f("grip", t->grip) };
    arm_wake();
    return err_json(r, arm_go(&p, q_i("ms", 600)));
}

static esp_err_t h_armxyz(httpd_req_t *r)
{
    q_load(r);
    arm6_pose_t used;
    arm_wake();
    const int e = arm_go_xyz(q_f("x", 150), q_f("y", -22), q_f("z", 40), q_f("down", 30), q_f("grip", 30), q_i("ms", 600), &used);
    char b[200];
    snprintf(b, sizeof b, "{\"ok\":%s,\"err\":%d,\"why\":\"%s\",\"pose\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}", e ? "false" : "true",
             e, arm6_err_text(e), used.yaw, used.sh, used.flex, used.roll, used.pitch, used.grip);
    return send_json(r, b);
}

static esp_err_t h_armcmd(httpd_req_t *r)
{
    q_load(r);
    char c[16] = "";
    q_str("c", c, sizeof c);
    if (!strcmp(c, "enable")) arm_cmd(PA_C_ENABLE, 0, 0, 0);
    else if (!strcmp(c, "limp")) { arm_anim_stop(); arm_cmd(PA_C_LIMP, 0, 0, 0); }
    else if (!strcmp(c, "hold")) arm_cmd(PA_C_HOLD, 0, 0, 0);
    else if (!strcmp(c, "stop")) { arm_anim_stop(); arm_cmd(PA_C_STOP, 0, 0, 0); }
    else if (!strcmp(c, "home") || !strcmp(c, "carry") || !strcmp(c, "ref") || !strcmp(c, "step")) {
        arm_wake();
        const arm6_pose_t *p = !strcmp(c, "home") ? &ARM6_POSE_HOME : !strcmp(c, "carry") ? &ARM6_POSE_CARRY
                             : !strcmp(c, "ref") ? &ARM6_POSE_REF : &ARM6_POSE_STEP;
        return err_json(r, arm_go(p, !strcmp(c, "ref") ? 1200 : 1000));
    }
    else return send_json(r, "{\"ok\":false,\"why\":\"unknown command\"}");
    return ok(r);
}

static esp_err_t h_armcal(httpd_req_t *r)
{
    q_load(r);
    char c[16] = "", v[16] = "";
    q_str("c", c, sizeof c);
    if (!strcmp(c, "jogm")) arm_cmd(PA_C_JOG_MOTOR, q_i("m", 0), 0, q_f("d", 0));
    else if (!strcmp(c, "swap")) arm_cmd(PA_C_SWAP_MODULES, 0, 0, 0);
    else if (!strcmp(c, "to")) arm_cmd(PA_C_MOTOR_TO, q_i("m", 0), 0, q_f("v", 155));
    else if (!strcmp(c, "jogj")) arm_cmd(PA_C_JOG_JOINT, q_i("j", 0), 0, q_f("d", 0));
    else if (!strcmp(c, "wiggle")) arm_cmd(PA_C_WIGGLE, q_i("m", 0), 0, 0);
    else if (!strcmp(c, "flip")) arm_cmd(PA_C_FLIP, q_i("j", 0), 0, 0);
    else if (!strcmp(c, "zero")) arm_cmd(PA_C_SET_ZERO, 0, 0, 0);
    else if (!strcmp(c, "zeroone")) arm_cmd(PA_C_SET_ZERO_ONE, q_i("j", 0), 0, 0);
    else if (!strcmp(c, "reset")) arm_cmd(PA_C_RESET_CAL, 0, 0, 0);
    else if (!strcmp(c, "getcal")) arm_cmd(PA_C_GET_CAL, 0, 0, 0);
    else if (!strcmp(c, "current")) arm_cmd(PA_C_SET_CURRENT, q_i("a", 0), q_i("g", 0), 0);
    else if (!strcmp(c, "speed")) arm_cmd(PA_C_SPEED, q_i("p", 100), 0, 0);
    else if (!strcmp(c, "param")) arm_cmd(PA_C_PARAM, q_i("m", 0), q_i("id", -1), q_f("v", 0));
    else if (!strcmp(c, "saveparams")) arm_cmd(PA_C_SAVE_PARAMS, 0, 0, 0);
    else if (!strcmp(c, "map") && q_str("v", v, sizeof v) && strlen(v) == 6) {
        uint8_t mp[6];
        for (int k = 0; k < 6; k++) mp[k] = (uint8_t)(v[k] - '0');
        arm_cmd_map(mp);
    } else return send_json(r, "{\"ok\":false,\"why\":\"unknown calibration command\"}");
    return ok(r);
}

/* ---- the one-button show-off demo: /api/show?d=250&h=30 (d = mm from the face to the object) ---- */
static esp_err_t h_show(httpd_req_t *r)
{
    q_load(r);
    arm_status_t a; arm_status(&a);
    motion_state_t m; motion_get(&m);
    if (!a.online) return send_json(r, "{\"ok\":false,\"why\":\"the arm is not connected\"}");
    if (!a.st.calibrated) return send_json(r, "{\"ok\":false,\"why\":\"the arm is not calibrated\"}");
    if (m.holding) return send_json(r, "{\"ok\":false,\"why\":\"it is holding something - Put down first\"}");
    motion_show(q_i("i", 0), q_f("d", 250), q_f("h", 30));
    return ok(r);
}

/* ---- pick ---- */
static esp_err_t h_pick(httpd_req_t *r)
{
    q_load(r);
    motion_pick(q_f("x", 0), q_f("y", 0), q_f("h", 30), q_i("assist", 0));
    return ok(r);
}

static esp_err_t h_pickctl(httpd_req_t *r)
{
    q_load(r);
    char c[16] = "";
    q_str("c", c, sizeof c);
    if (!strcmp(c, "grab")) motion_pick_grab();
    else if (!strcmp(c, "drop")) motion_pick_drop();
    else if (!strcmp(c, "cancel")) motion_pick_cancel();
    else if (!strcmp(c, "nudge")) motion_pick_nudge(q_f("dx", 0), q_f("dy", 0), q_f("dz", 0));
    else return send_json(r, "{\"ok\":false}");
    return ok(r);
}

static esp_err_t h_odo(httpd_req_t *r)
{
    q_load(r);
    if (q_has("reset")) motion_reset_odo();
    if (q_has("squeeze")) motion_set_squeeze(q_i("squeeze", 750));
    if (q_has("f") || q_has("t")) {
        motion_state_t m; motion_get(&m);
        motion_set_odo(q_f("f", m.fwd_k), q_f("t", m.turn_k));
    }
    return ok(r);
}

/* ---- servo studio (the dog's 12) ---- */
static esp_err_t h_studio(httpd_req_t *r)
{
    q_load(r);
    const int id = q_i("id", 0);
    if (q_has("delta")) motion_studio_delta(id, q_f("delta", 0));
    if (q_has("off")) servos_set_offset(id, q_f("off", 0));
    if (q_has("save")) return send_json(r, servos_save_offsets() ? "{\"ok\":true,\"why\":\"offsets saved\"}" : "{\"ok\":false,\"why\":\"NVS write failed\"}");
    if (q_has("reload")) servos_reload_offsets();
    return ok(r);
}

/* ---- /api/wifi?ss=..&sp=..  router to join (empty ss = hotspot only); saves and restarts ---- */
static esp_err_t h_wifi(httpd_req_t *r)
{
    q_load(r);
    char ss[33] = "", sp[65] = "";
    if (!q_str("ss", ss, sizeof ss)) return send_json(r, "{\"ok\":false,\"why\":\"no ss\"}");
    urldecode(ss);
    const int have_pass = q_str("sp", sp, sizeof sp) && sp[0];
    if (have_pass) urldecode(sp);
    send_json(r, "{\"ok\":true,\"why\":\"saved - restarting\"}");
    net_set_router(ss, have_pass ? sp : NULL);
    return ESP_OK;
}

void web_start(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 24;
    cfg.stack_size = 8192;
    cfg.lru_purge_enable = true;
    cfg.core_id = 0;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) { ESP_LOGE(TAG, "web server did not start"); return; }
    const struct { const char *uri; esp_err_t (*fn)(httpd_req_t *); } H[] = {
        { "/", h_index }, { "/api/state", h_state }, { "/api/moves", h_moves }, { "/api/joy", h_joy },
        { "/api/mode", h_mode }, { "/api/height", h_height }, { "/api/body", h_body }, { "/api/dance", h_dance },
        { "/api/anim", h_anim }, { "/api/arm", h_arm }, { "/api/armxyz", h_armxyz }, { "/api/armcmd", h_armcmd },
        { "/api/armcal", h_armcal }, { "/api/pick", h_pick }, { "/api/pickctl", h_pickctl }, { "/api/odo", h_odo },
        { "/api/studio", h_studio }, { "/api/wifi", h_wifi }, { "/api/show", h_show },
    };
    for (unsigned i = 0; i < sizeof H / sizeof H[0]; i++) {
        httpd_uri_t u = { .uri = H[i].uri, .method = HTTP_GET, .handler = H[i].fn };
        httpd_register_uri_handler(srv, &u);
    }
    ESP_LOGI(TAG, "web page at http://192.168.4.1");
}
