//! MIDI CC input via the ALSA sequencer (Linux only).
//! Auto-connects to every hardware MIDI source and follows hotplug through System:Announce.

const std = @import("std");
const build_options = @import("build_options");

pub const enabled = build_options.midi_enabled;

const c = if (enabled) @import("alsa_c") else struct {};

const max_sources = 32;

const Addr = struct { client: u8, port: u8 };

var seq: if (enabled) ?*c.snd_seq_t else void = if (enabled) null else {};
var own_client: c_int = -1;
var own_port: c_int = -1;

var sources: [max_sources]Addr = undefined;
var sources_len: usize = 0;

/// Latest value per CC number (0..127). Starts centered.
pub var cc_values: [128]u8 = @splat(64);
pub var last_cc: ?u8 = null;
pub var last_value: u8 = 0;
/// Increments on every CC message; lets MIDI learn detect a newly moved control.
pub var cc_event_count: u32 = 0;

/// Relative steps received this frame per CC, for endless encoders and jog wheels.
/// Values 1..63 count as +1..+63 (clockwise), 65..127 as -63..-1 (counter-clockwise).
pub var frame_delta: [128]i32 = @splat(0);

pub fn relativeSteps(value: u8) i32 {
    if (value == 0 or value == 64) return 0;
    return if (value < 64) @as(i32, value) else @as(i32, value) - 128;
}

/// Every CC and note received so far, for the input list in the UI.
pub var cc_seen: [128]bool = @splat(false);
/// MIDI channel (1-16) of the last message for each CC.
pub var cc_channel: [128]u8 = @splat(0);
pub var note_seen: [128]bool = @splat(false);
/// Velocity while held, 0 when released.
pub var note_values: [128]u8 = @splat(0);
pub var note_channel: [128]u8 = @splat(0);
pub var last_note: ?u8 = null;

pub fn isConnected() bool {
    return sources_len > 0;
}

/// Maps a CC to -1..1 with 64 as center.
pub fn centered(cc: u8) f32 {
    const v: f32 = @floatFromInt(cc_values[cc & 0x7f]);
    return std.math.clamp((v - 64.0) / 63.5, -1, 1);
}

/// Maps a CC to 0..1.
pub fn unipolar(cc: u8) f32 {
    const v: f32 = @floatFromInt(cc_values[cc & 0x7f]);
    return v / 127.0;
}

pub fn init() !void {
    if (!enabled) return;

    var handle: ?*c.snd_seq_t = null;
    if (c.snd_seq_open(&handle, "default", c.SND_SEQ_OPEN_INPUT, c.SND_SEQ_NONBLOCK) < 0)
        return error.MidiOpenFailed;
    errdefer _ = c.snd_seq_close(handle);

    _ = c.snd_seq_set_client_name(handle, "dronesim");
    own_client = c.snd_seq_client_id(handle);

    own_port = c.snd_seq_create_simple_port(
        handle,
        "flight input",
        c.SND_SEQ_PORT_CAP_WRITE | c.SND_SEQ_PORT_CAP_SUBS_WRITE,
        c.SND_SEQ_PORT_TYPE_MIDI_GENERIC | c.SND_SEQ_PORT_TYPE_APPLICATION,
    );
    if (own_port < 0) return error.MidiPortFailed;

    seq = handle;

    // Hotplug notifications
    _ = c.snd_seq_connect_from(handle, own_port, c.SND_SEQ_CLIENT_SYSTEM, c.SND_SEQ_PORT_SYSTEM_ANNOUNCE);

    connectExistingSources();
}

pub fn deinit() void {
    if (!enabled) return;
    if (seq) |handle| _ = c.snd_seq_close(handle);
    seq = null;
    sources_len = 0;
}

/// Drains pending events. Call once per frame.
pub fn poll() void {
    if (!enabled) return;
    const handle = seq orelse return;

    frame_delta = @splat(0);

    while (true) {
        var ev: [*c]c.snd_seq_event_t = null;
        const res = c.snd_seq_event_input(handle, &ev);
        if (res == -@as(c_int, @backingInt(std.posix.E.NOSPC))) continue; // input overrun, keep reading
        if (res < 0 or ev == null) break;

        switch (ev.*.type) {
            c.SND_SEQ_EVENT_CONTROLLER => {
                const param: u8 = @intCast(ev.*.data.control.param & 0x7f);
                const value: u8 = @intCast(std.math.clamp(ev.*.data.control.value, 0, 127));
                cc_values[param] = value;
                frame_delta[param] += relativeSteps(value);
                cc_seen[param] = true;
                cc_channel[param] = ev.*.data.control.channel + 1;
                last_cc = param;
                last_value = value;
                cc_event_count +%= 1;
            },
            c.SND_SEQ_EVENT_NOTEON, c.SND_SEQ_EVENT_NOTEOFF => {
                const note: u8 = ev.*.data.note.note & 0x7f;
                // NOTEON with velocity 0 is a release too
                note_values[note] = if (ev.*.type == c.SND_SEQ_EVENT_NOTEON) ev.*.data.note.velocity else 0;
                note_seen[note] = true;
                note_channel[note] = ev.*.data.note.channel + 1;
                last_note = note;
            },
            c.SND_SEQ_EVENT_PORT_START => {
                const addr = ev.*.data.addr;
                tryConnect(addr.client, addr.port);
            },
            c.SND_SEQ_EVENT_PORT_EXIT => {
                const addr = ev.*.data.addr;
                removeSource(addr.client, addr.port);
            },
            c.SND_SEQ_EVENT_CLIENT_EXIT => {
                removeClient(ev.*.data.addr.client);
            },
            else => {},
        }
    }
}

fn connectExistingSources() void {
    const handle = seq orelse return;

    var cinfo: ?*c.snd_seq_client_info_t = null;
    var pinfo: ?*c.snd_seq_port_info_t = null;
    if (c.snd_seq_client_info_malloc(&cinfo) < 0) return;
    defer c.snd_seq_client_info_free(cinfo);
    if (c.snd_seq_port_info_malloc(&pinfo) < 0) return;
    defer c.snd_seq_port_info_free(pinfo);

    c.snd_seq_client_info_set_client(cinfo, -1);
    while (c.snd_seq_query_next_client(handle, cinfo) >= 0) {
        const client = c.snd_seq_client_info_get_client(cinfo);
        c.snd_seq_port_info_set_client(pinfo, client);
        c.snd_seq_port_info_set_port(pinfo, -1);
        while (c.snd_seq_query_next_port(handle, pinfo) >= 0) {
            tryConnectInfo(pinfo);
        }
    }
}

fn tryConnect(client: u8, port: u8) void {
    const handle = seq orelse return;

    var pinfo: ?*c.snd_seq_port_info_t = null;
    if (c.snd_seq_port_info_malloc(&pinfo) < 0) return;
    defer c.snd_seq_port_info_free(pinfo);

    if (c.snd_seq_get_any_port_info(handle, client, port, pinfo) < 0) return;
    tryConnectInfo(pinfo);
}

fn tryConnectInfo(pinfo: ?*c.snd_seq_port_info_t) void {
    const handle = seq orelse return;

    const client = c.snd_seq_port_info_get_client(pinfo);
    const port = c.snd_seq_port_info_get_port(pinfo);

    if (client == c.SND_SEQ_CLIENT_SYSTEM or client == own_client) return;

    const caps = c.snd_seq_port_info_get_capability(pinfo);
    const needed_caps = c.SND_SEQ_PORT_CAP_READ | c.SND_SEQ_PORT_CAP_SUBS_READ;
    if (caps & needed_caps != needed_caps) return;

    // Only real devices: skips Midi Through and software clients
    const port_type = c.snd_seq_port_info_get_type(pinfo);
    if (port_type & c.SND_SEQ_PORT_TYPE_HARDWARE == 0) return;
    if (port_type & c.SND_SEQ_PORT_TYPE_MIDI_GENERIC == 0) return;

    const name = std.mem.span(c.snd_seq_port_info_get_name(pinfo));
    if (std.mem.startsWith(u8, name, "Midi Through")) return;

    if (sources_len >= max_sources) return;
    if (c.snd_seq_connect_from(handle, own_port, client, port) < 0) {
        std.log.warn("MIDI: failed to connect to {s} ({}:{})", .{ name, client, port });
        return;
    }

    sources[sources_len] = .{ .client = @intCast(client), .port = @intCast(port) };
    sources_len += 1;
    std.log.info("MIDI: connected to {s} ({}:{})", .{ name, client, port });
}

fn removeSource(client: u8, port: u8) void {
    var i: usize = 0;
    while (i < sources_len) {
        if (sources[i].client == client and sources[i].port == port) {
            sources[i] = sources[sources_len - 1];
            sources_len -= 1;
            std.log.info("MIDI: disconnected ({}:{})", .{ client, port });
        } else i += 1;
    }
}

fn removeClient(client: u8) void {
    var i: usize = 0;
    while (i < sources_len) {
        if (sources[i].client == client) {
            sources[i] = sources[sources_len - 1];
            sources_len -= 1;
            std.log.info("MIDI: disconnected client {}", .{client});
        } else i += 1;
    }
}
