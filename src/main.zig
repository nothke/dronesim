const std = @import("std");

const sokol = @import("sokol");
const slog = sokol.log;
const sg = sokol.gfx;
const sapp = sokol.app;
const sglue = sokol.glue;

const vec3 = @import("math.zig").Vec3;
const mat4 = @import("math.zig").Mat4;

const shd = @import("shaders/texcube.glsl.zig");

const simgui = sokol.imgui;
const ig = @import("cimgui");
const phy = @import("zphysics");
const physics = @import("physics.zig");
const zgltf = @import("zgltf");
const zigimg = @import("zigimg");

const ini = @import("ini.zig");
const midi = @import("midi.zig");
const gltf = @import("gltf.zig");

const asset = @import("asset.zig");
const AssetBlock = asset.AssetBlock;
const Texture = asset.Texture;
const Mesh = asset.Mesh;
const Primitive = asset.Primitive;
const Node = asset.Node;
const MeshData = asset.MeshData;
const Material = asset.Material;

const c = @import("gamepad_c");

const max_cubes = 1024;
const max_bodies = 10240;

// MARK: state
const state = struct {
    const drone = struct {
        var pos: vec3 = vec3.zero();
        var velo: vec3 = vec3.zero();
        var angVelo: vec3 = vec3.zero(); // pitch, yaw, roll
        var rot: vec3 = vec3.zero();
    };

    var pass_action: sg.PassAction = .{};
    var pip: sg.Pipeline = .{};
    var bind: sg.Bindings = .{};
    var view: mat4 = mat4.identity();

    var physics_system: *phy.PhysicsSystem = undefined;
    var droneBodyId: phy.BodyId = undefined;

    var cubesBuffer: [max_cubes]WorldCube = undefined;
    var cubes: std.ArrayListUnmanaged(WorldCube) = undefined;

    var attachedGamepad: ?*c.struct_Gamepad_device = null; //

    var gamepadInputThrottle: f32 = -1;

    var iterationsToNextGamepadPoll: u8 = 0;
    const iterationsToWaitForGamepadPoll = 60;

    var inputSource: InputSource = .gamepad;

    var gpa: std.heap.DebugAllocator(.{}) = undefined;

    var checkerboard_tex_view: sg.View = undefined;
    var white_tex_view: sg.View = undefined;

    var start_pos = vec3.new(0, 1, 20);

    var break_after_backend_query = false;
};

var configData = struct {
    thrustForceMult: f32 = 200,
    rollPitchTorqueMult: f32 = 0.5,
    yawTorqueMult: f32 = 0.1,
    dragMult: f32 = 2.0,
    angularDragMult: f32 = 0.5,
    cameraTilt: f32 = 20,
    maxVerticalSpeed: f32 = 30,
}{};

const configPath = "config.ini";
const bindingsPath = "bindings.ini";

const Axis = struct {
    id: u8 = 0,
    deadzone: f32 = 0.2,
};

const AxisBindings = struct {
    throttle: Axis = .{ .id = 5 },
    pitch: Axis = .{ .id = 4 },
    roll: Axis = .{ .id = 3 },
    yaw: Axis = .{ .id = 0 },
};

var axisBindings: AxisBindings = .{};

const InputSource = enum { keyboard, gamepad, midi };

const MidiAxis = struct {
    cc: u8 = 0,
    deadzone: f32 = 0.05,
    invert: bool = false,
    /// For jog wheels / endless encoders that send steps instead of a position.
    relative: bool = false,
    /// Axis change per relative step.
    sensitivity: f32 = 0.02,
    /// How fast a relative axis returns to center, per second. Not used for throttle.
    return_speed: f32 = 2.0,
};

const MidiBindings = struct {
    throttle: MidiAxis = .{ .cc = 0 },
    roll: MidiAxis = .{ .cc = 1 },
    pitch: MidiAxis = .{ .cc = 2 },
    yaw: MidiAxis = .{ .cc = 3 },
};

var midiBindings: MidiBindings = .{};

const midi_axis_names = @typeInfo(MidiBindings).@"struct".field_names;

/// MIDI learn: index into midi_axis_names waiting for a control to move.
var midiLearnAxis: ?usize = null;
var midiLearnStartCount: u32 = 0;

fn updateMidiLearn() void {
    const axis_index = midiLearnAxis orelse return;
    if (midi.cc_event_count == midiLearnStartCount) return;
    const cc = midi.last_cc orelse return;

    inline for (midi_axis_names, 0..) |field_name, i| {
        if (i == axis_index) {
            @field(midiBindings, field_name).cc = cc;
            std.log.info("MIDI: bound {s} to CC {}", .{ field_name, cc });
        }
    }
    midiLearnAxis = null;
    saveBindingsOrLog();
}

/// Accumulated values of axes in relative mode, indexed like midi_axis_names.
var midiRelativeValues: [midi_axis_names.len]f32 = @splat(0);

fn midiAxisIndex(comptime name: []const u8) usize {
    inline for (midi_axis_names, 0..) |field_name, i| {
        if (comptime std.mem.eql(u8, field_name, name)) return i;
    }
    @compileError("unknown MIDI axis " ++ name);
}

/// Adds this frame's jog steps to a relative axis. Centered axes drift back to 0 at return_speed.
fn updateMidiRelative(comptime name: []const u8, dt: f32, min: f32, max: f32, returns: bool) f32 {
    const axis = @field(midiBindings, name);
    const value = &midiRelativeValues[midiAxisIndex(name)];

    const steps: f32 = @floatFromInt(midi.frame_delta[axis.cc]);
    const direction: f32 = if (axis.invert) -1 else 1;

    if (steps == 0 and returns) {
        const step = axis.return_speed * dt;
        value.* = if (value.* > 0) @max(0, value.* - step) else @min(0, value.* + step);
    }

    value.* = std.math.clamp(value.* + steps * axis.sensitivity * direction, min, max);
    return value.*;
}

fn midiAxisInput(comptime name: []const u8, dt: f32) f32 {
    const axis = @field(midiBindings, name);
    if (axis.relative) return updateMidiRelative(name, dt, -1, 1, true);

    const v = axisInput(midi.centered(axis.cc), axis.deadzone);
    return if (axis.invert) -v else v;
}

fn midiThrottleInput(dt: f32) f32 {
    const axis = midiBindings.throttle;
    // A relative throttle holds its value so letting go of the wheel doesn't drop the drone
    if (axis.relative) return updateMidiRelative("throttle", dt, 0, 1, false);

    const v = midi.unipolar(axis.cc);
    return if (axis.invert) 1 - v else v;
}

var io: std.Io = undefined;

const WorldCube = struct {
    pos: vec3,
    size: vec3,
    bodyId: phy.BodyId,
};

fn createBox(body_interface: *phy.BodyInterface, pos: vec3, size: vec3) void {
    const bodyId = physics.createBoxBody(body_interface, size, pos, false) catch unreachable;
    state.cubes.appendAssumeCapacity(.{ .pos = pos, .size = size, .bodyId = bodyId });
}

fn gamepadOnDeviceAttached(device: [*c]c.struct_Gamepad_device, context: ?*anyopaque) callconv(.c) void {
    _ = context;

    const devicePtr: *c.struct_Gamepad_device = @ptrCast(device.?);

    state.attachedGamepad = devicePtr;

    std.log.info("Controller attached: {s}, buttons: {}, axes {}, vendor/product: {}/{}", .{
        devicePtr.description,
        devicePtr.numAxes,
        devicePtr.numButtons,
        devicePtr.vendorID,
        devicePtr.productID,
    });
}

fn gamepadOnDeviceDetached(device: [*c]c.struct_Gamepad_device, context: ?*anyopaque) callconv(.c) void {
    _ = context;

    const devicePtr: *c.struct_Gamepad_device = @ptrCast(device.?);

    if (devicePtr == state.attachedGamepad)
        state.attachedGamepad = null;
}

fn gamepadOnAxisMove(
    device: [*c]c.struct_Gamepad_device,
    axisId: c_uint,
    value: f32,
    lastValue: f32,
    timestamp: f64,
    context: ?*anyopaque,
) callconv(.c) void {
    _ = device;
    _ = timestamp;
    _ = context;
    // _ = axisId;
    // _ = value;
    _ = lastValue;
    if (axisId == axisBindings.throttle.id)
        state.gamepadInputThrottle = axisInput(value, axisBindings.throttle.deadzone);
    // std.log.info("axis moved: {}, went from: {} to: {}", .{ axisId, lastValue, value });
}

var asset_block: AssetBlock = .{};

// MARK: initSystems()
fn initSystems() !void {

    // Gamepad

    c.Gamepad_deviceAttachFunc(gamepadOnDeviceAttached, null);
    c.Gamepad_deviceRemoveFunc(gamepadOnDeviceDetached, null);
    c.Gamepad_axisMoveFunc(gamepadOnAxisMove, null);
    c.Gamepad_init();

    // MIDI

    midi.init() catch |err| {
        std.log.warn("MIDI unavailable: {}", .{err});
    };

    // Create debug assets

    state.checkerboard_tex_view = sg.makeView(.{
        .texture = .{
            .image = sg.makeImage(.{
                .width = 4,
                .height = 4,
                .data = sg.asRange(&[4 * 4]u32{
                    0xFFFFFFFF, 0x00000000, 0xFFFFFFFF, 0x00000000,
                    0x00000000, 0xFFFFFFFF, 0x00000000, 0xFFFFFFFF,
                    0xFFFFFFFF, 0x00000000, 0xFFFFFFFF, 0x00000000,
                    0x00000000, 0xFFFFFFFF, 0x00000000, 0xFFFFFFFF,
                }),
            }),
        },
    });

    state.white_tex_view = sg.makeView(.{
        .texture = .{
            .image = sg.makeImage(.{
                .width = 1,
                .height = 1,
                .data = sg.asRange(&[_]u32{0xFFFFFFFF}),
            }),
        },
    });

    // Physics #INITPHYSICS

    const alloc = std.heap.page_allocator;

    try phy.init(alloc, .{});

    const broadphase_layer_interface = try alloc.create(physics.BroadPhaseLayerInterface);
    broadphase_layer_interface.* = physics.BroadPhaseLayerInterface.init();

    const object_vs_broad_phase_layer_filter = try alloc.create(physics.ObjectVsBroadPhaseLayerFilter);
    object_vs_broad_phase_layer_filter.* = .{};

    const object_layer_pair_filter = try alloc.create(physics.ObjectLayerPairFilter);
    object_layer_pair_filter.* = .{};

    const contact_listener = try alloc.create(physics.ContactListener);
    contact_listener.* = .{};

    state.physics_system = try phy.PhysicsSystem.create(
        @as(*const phy.BroadPhaseLayerInterface, @ptrCast(broadphase_layer_interface)),
        @as(*const phy.ObjectVsBroadPhaseLayerFilter, @ptrCast(object_vs_broad_phase_layer_filter)),
        @as(*const phy.ObjectLayerPairFilter, @ptrCast(object_layer_pair_filter)),
        .{
            .max_bodies = max_bodies,
            .num_body_mutexes = 0,
            .max_body_pairs = 1024,
            .max_contact_constraints = 1024,
        },
    );

    const body_interface = state.physics_system.getBodyInterfaceMut();

    // physics spawning

    // #DRONEINIT
    state.droneBodyId = try physics.createBoxBody(body_interface, vec3.new(0.1, 0.1, 0.1), state.start_pos, true);

    state.cubes = std.ArrayListUnmanaged(WorldCube).initBuffer(&state.cubesBuffer);

    // Ground
    createBox(body_interface, vec3.new(0, -100, 0), vec3.new(1000, 100, 1000));

    // Load map from gltf

    {
        state.gpa = .init;

        const gltf_buffer: []align(4) const u8 = try std.Io.Dir.cwd().readFileAllocOptions(
            io,
            "art/map.glb",
            state.gpa.allocator(),
            std.Io.Limit.limited(std.math.maxInt(usize)),
            .@"4",
            null,
        );
        defer state.gpa.allocator().free(gltf_buffer);

        asset_block = try gltf.load(state.gpa.allocator(), gltf_buffer);
    }

    // Create mesh colliders for map #COLLIDERS

    {
        std.log.info("-- Creating colliders --", .{});

        for (asset_block.meshes.items, 0..) |mesh, mi| {
            for (mesh.primitives.items, 0..) |*primitive, pi| {
                if (primitive.data) |mesh_data| {
                    std.log.info("- mesh: {} prim: {}", .{ mi, pi });
                    primitive.collider = try physics.createMeshCollider(mesh_data);
                }
            }
        }

        std.log.info("-- Creating physics for nodes --", .{});

        var total_bodies: i32 = 0;
        for (asset_block.nodes.items) |*node| {
            std.log.info("Making physics body for node: {s}", .{node.name});
            if (node.mesh) |mesh| {
                for (mesh.primitives.items) |primitive| {
                    std.log.info("- prim: {}", .{total_bodies});
                    if (primitive.collider) |collider| {
                        _ = try physics.addStaticBody(
                            body_interface,
                            collider,
                            node.m.getTranslation(),
                            node.m.getRotation(),
                        );
                    }
                    total_bodies += 1;
                }
            }
        }
    }

    state.physics_system.optimizeBroadPhase();
}

// #INIT MARK: init()
export fn init() void {
    sg.setup(.{
        .environment = sglue.environment(),
        .logger = .{ .func = slog.func },
        .buffer_pool_size = 1024,
    });

    simgui.setup(.{
        .logger = .{ .func = slog.func },
    });

    std.log.info("Sokol backend: {}", .{sg.queryBackend()});

    if (state.break_after_backend_query) {
        sapp.requestQuit();
        return;
    }

    // ...and a sampler object with default attributes
    state.bind.samplers[shd.SMP_smp] = sg.makeSampler(.{});

    // shader and pipeline object
    state.pip = sg.makePipeline(.{
        .shader = sg.makeShader(shd.texcubeShaderDesc(sg.queryBackend())),
        .layout = init: {
            var l = sg.VertexLayoutState{};
            l.attrs[shd.ATTR_texcube_pos].format = .FLOAT3;
            l.attrs[shd.ATTR_texcube_color0].format = .UBYTE4N;
            l.attrs[shd.ATTR_texcube_texcoord0].format = .FLOAT2;
            break :init l;
        },
        .index_type = .UINT32,
        .depth = .{
            .compare = .LESS_EQUAL,
            .write_enabled = true,
        },
        .cull_mode = .BACK,
        .face_winding = .CCW,
    });

    // pass action for clearing the frame buffer
    state.pass_action.colors[0] = .{
        .load_action = .CLEAR,
        .clear_value = .{ .r = 0.25, .g = 0.5, .b = 0.75, .a = 1 },
    };

    initSystems() catch unreachable;
}

fn keyAxisInput(negative: bool, positive: bool) f32 {
    return if (negative) -1 else (if (positive) 1 else 0);
}

fn axisInput(rawInput: f32, deadzone: f32) f32 {
    const abs = @max(0, (@abs(rawInput) * (1 + deadzone * 2) - deadzone * 2));
    if (std.math.sign(rawInput) > 0)
        return abs
    else
        return -abs;
}

fn drawCube(vp: *const mat4, pos: vec3, size: vec3) void {
    const scale = mat4.scale(size);

    const model = mat4.translate(pos).mul(scale);

    const vs_params = shd.VsParams{ .mvp = vp.mul(model) };

    sg.applyUniforms(shd.UB_vs_params, sg.asRange(&vs_params));
    sg.draw(0, 36, 1);
}

// #LOOP MARK: frame()
export fn frame() void {
    if (state.break_after_backend_query)
        return;

    simgui.newFrame(.{
        .width = sapp.width(),
        .height = sapp.height(),
        .delta_time = sapp.frameDuration(),
        .dpi_scale = 1,
    });

    const dt: f32 = @floatCast(sapp.frameDuration());

    // #input

    if (state.iterationsToNextGamepadPoll > state.iterationsToWaitForGamepadPoll) {
        state.iterationsToNextGamepadPoll = 0;
        c.Gamepad_detectDevices();
    }
    state.iterationsToNextGamepadPoll += 1;

    c.Gamepad_processEvents();
    midi.poll();
    updateMidiLearn();

    var yAccel: f32 = keyAxisInput(false, input_state.throttle_up);
    var pitchAccel: f32 = keyAxisInput(input_state.pitch_down, input_state.pitch_up);
    var rollAccel: f32 = keyAxisInput(input_state.roll_left, input_state.roll_right);
    var yawAccel: f32 = keyAxisInput(input_state.yaw_left, input_state.yaw_right);

    switch (state.inputSource) {
        .keyboard => {},
        .gamepad => if (state.attachedGamepad) |gpad| {
            yAccel = (1 + state.gamepadInputThrottle) * 0.5; // gpad.axisStates[5]
            yawAccel = axisInput(gpad.axisStates[axisBindings.yaw.id], axisBindings.yaw.deadzone);
            rollAccel = axisInput(gpad.axisStates[axisBindings.roll.id], axisBindings.roll.deadzone);
            pitchAccel = axisInput(gpad.axisStates[axisBindings.pitch.id], axisBindings.pitch.deadzone);
        },
        .midi => if (midi.isConnected()) {
            yAccel = midiThrottleInput(dt);
            yawAccel = midiAxisInput("yaw", dt);
            rollAccel = midiAxisInput("roll", dt);
            pitchAccel = midiAxisInput("pitch", dt);
        },
    }

    yAccel = std.math.clamp(yAccel, 0, 1);
    pitchAccel = std.math.clamp(pitchAccel, -1, 1);
    rollAccel = std.math.clamp(rollAccel, -1, 1);
    yawAccel = std.math.clamp(yawAccel, -1, 1);

    // physics #PHYSICSUPDATE

    if (input_state.restart) {
        var bi = state.physics_system.getBodyInterfaceMut();
        bi.setPositionRotationAndVelocity(
            state.droneBodyId,
            state.start_pos.asArr(),
            .{ 0, 0, 0, 1 },
            .{ 0, 0, 0 },
            .{ 0, 0, 0 },
        );
    }

    const mutBodies = state.physics_system.getBodiesMutUnsafe();

    var d_right = vec3.right();
    var vertical_speed_kmh: f32 = 0;

    for (mutBodies) |body| {
        if (!phy.isValidBodyPointer(body) or body.motion_properties == null) continue;

        if (body.id == state.droneBodyId) {
            // #DRONEUPDATE

            const rot_mat = mat4.rotateByQuat(body.rotation);
            const d_up = rot_mat.up();
            d_right = rot_mat.right();

            const vertical_speed = vec3.fromArr(body.getLinearVelocity()).dot(d_up);
            vertical_speed_kmh = vertical_speed * 3.6;
            const speed_limit_mult: f32 = std.math.clamp(1 - vertical_speed / configData.maxVerticalSpeed, 0, 1);

            const upForce = vec3.mul(d_up, yAccel * configData.thrustForceMult * speed_limit_mult);
            body.addForce(upForce.asArr());
            body.addTorque(.{
                configData.rollPitchTorqueMult * pitchAccel,
                configData.yawTorqueMult * yawAccel,
                configData.rollPitchTorqueMult * rollAccel,
            });

            body.applyBuoyancyImpulse(
                .{ 0, body.position[1] + 100, 0 },
                .{ 0, 1, 0 },
                0.01,
                configData.dragMult,
                configData.angularDragMult,
                .{ 0, 0, 0 },
                .{ 0, -9.81, 0 },
                dt,
            );
        }
    }

    const bodies = state.physics_system.getBodiesUnsafe();

    var speedKmH: f32 = 0;

    for (bodies) |body| {
        if (!phy.isValidBodyPointer(body) or body.motion_properties == null) continue;

        if (body.motion_type == .dynamic) {
            var v = mat4.identity();
            const dpos = body.getWorldTransform().position;

            const r = body.getWorldTransform().rotation;

            speedKmH = vec3.fromArr(body.getLinearVelocity()).len() * 3.6;

            const camTilt = mat4.rotate(-configData.cameraTilt, d_right);
            const rotMat = mat4.rotateFromMat3(&r);

            v = v.mul(rotMat);
            v = v.mul(camTilt);
            v = v.mul(mat4.translate(vec3.new(dpos[0], dpos[1], dpos[2]).mul(-1)));

            state.view = v;
        }
    }

    state.physics_system.update(dt, .{ .collision_steps = 10 }) catch unreachable;

    // drawing

    // camera projection
    const aspect = sapp.widthf() / sapp.heightf();
    const proj = mat4.persp(110.0, aspect, 0.01, 10000.0);

    const vp = proj.mul(state.view);

    // vs params

    {
        // #GUI
        var b = true;
        ig.igSetNextWindowSize(.{ .x = 380, .y = 0 }, 0);
        _ = ig.igBegin("window", &b, 0);
        defer ig.igEnd();

        ig.igText("speed kmh: %.2f", speedKmH);
        ig.igText("vert speed kmh: %.2f", vertical_speed_kmh);

        ig.igText("Input:");
        inline for (@typeInfo(InputSource).@"enum".field_names) |source_name| {
            ig.igSameLine();
            if (ig.igRadioButton(source_name, state.inputSource == @field(InputSource, source_name)))
                state.inputSource = @field(InputSource, source_name);
        }

        var strbuf = std.mem.zeroes([64]u8);
        if (state.inputSource == .midi) {
            if (!midi.enabled) {
                ig.igText("MIDI: not supported on this platform");
            } else if (midi.isConnected()) {
                ig.igText("MIDI: connected");
            } else {
                ig.igText("MIDI: not found");
            }

            drawMidiInputs(&strbuf);
        } else if (state.attachedGamepad) |gpad| {
            ig.igText("Device: %s", gpad.description);

            for (0..gpad.numAxes) |i| {
                var axisValue = gpad.axisStates[i];
                const axisName = std.fmt.bufPrintSentinel(&strbuf, "axis {}", .{i}, 0) catch unreachable;
                _ = ig.igSliderFloat(axisName.ptr, &axisValue, -1, 1);
            }
        }

        ig.igText("Inputs:");
        _ = ig.igSliderFloat("roll", &rollAccel, -1, 1);
        _ = ig.igSliderFloat("pitch", &pitchAccel, -1, 1);
        _ = ig.igSliderFloat("yaw", &yawAccel, -1, 1);
        _ = ig.igSliderFloat("throttle", &yAccel, 0, 1);
    }

    simgui.flush();

    // rendering #RENDER #DRAW
    sg.beginPass(.{ .action = state.pass_action, .swapchain = sglue.swapchain() });
    sg.applyPipeline(state.pip);

    for (asset_block.nodes.items) |node| {
        if (node.mesh) |mesh| {
            for (mesh.primitives.items) |primitive| {
                var color = [4]f32{ 1, 1, 1, 1 };

                if (primitive.material) |material| {
                    if (material.texture) |texture| {
                        state.bind.views[shd.VIEW_tex] = texture.view;
                    } else {
                        state.bind.views[shd.VIEW_tex] = state.white_tex_view;
                    }

                    color = material.color;
                } else {
                    state.bind.views[shd.VIEW_tex] = state.white_tex_view;
                    color = [4]f32{ 1, 0, 1, 1 };
                }

                state.bind.vertex_buffers[0] = primitive.vertex_buffer;
                state.bind.index_buffer = primitive.index_buffer;

                sg.applyBindings(state.bind);

                const vs_params = shd.VsParams{
                    .mvp = vp.mul(node.m),
                };

                sg.applyUniforms(shd.UB_vs_params, sg.asRange(&vs_params));

                const fs_params = shd.FsParams{
                    .u_color = color,
                };

                sg.applyUniforms(shd.UB_fs_params, sg.asRange(&fs_params));

                sg.draw(0, primitive.index_count, 1);
            }
        }
    }

    // for (state.cubes.items) |cube| {
    //     drawCube(&vp, cube.pos, cube.size);
    // }

    simgui.draw();

    sg.endPass();

    sg.commit();
}

// #INPUT

pub const InputMap = struct {
    const K = sapp.Keycode;

    pub var throttle_up = K.W;
    pub var throttle_down = K.S;
    pub var pitch_up = K.DOWN;
    pub var pitch_down = K.UP;
    pub var roll_left = K.LEFT;
    pub var roll_right = K.RIGHT;
    pub var yaw_left = K.A;
    pub var yaw_right = K.D;
    pub var exit = K.ESCAPE;
    pub var restart = K.R;
};

var input_state = std.enums.EnumFieldStruct(std.meta.DeclEnum(InputMap), bool, false){};

// #INPUT MARK: input()
export fn input(event: ?*const sapp.Event) void {
    const ev = event.?;

    if (simgui.handleEvent(ev.*))
        return;

    inline for (@typeInfo(@TypeOf(input_state)).@"struct".field_names) |field_name| {
        const key: sapp.Keycode = @field(InputMap, field_name);
        if (ev.key_code == key) {
            switch (ev.type) {
                .KEY_DOWN => @field(input_state, field_name) = true,
                .KEY_UP => @field(input_state, field_name) = false,
                else => {},
            }
        }
    }

    if (input_state.exit)
        sapp.requestQuit();
}

/// Returns the name of the axis bound to this CC, or null.
fn midiBoundAxis(cc: u8) ?[]const u8 {
    inline for (@typeInfo(MidiBindings).@"struct".field_names) |field_name| {
        if (@field(midiBindings, field_name).cc == cc) return field_name;
    }
    return null;
}

/// Lists every CC and note received so far with its live value, so you can see which id a control uses.
fn drawMidiBindings(strbuf: []u8) void {
    ig.igSeparatorText("Bindings");

    inline for (midi_axis_names, 0..) |field_name, i| {
        const binding = &@field(midiBindings, field_name);
        const learning = midiLearnAxis == i;

        const text = std.fmt.bufPrintSentinel(strbuf, "{s:<8} CC {}", .{ field_name, binding.cc }, 0) catch unreachable;
        ig.igText("%s", text.ptr);

        ig.igSameLine();
        if (learning) {
            if (ig.igButton("Move a control... (cancel)##learn_" ++ field_name))
                midiLearnAxis = null;
        } else if (ig.igButton("Bind##learn_" ++ field_name)) {
            midiLearnAxis = i;
            midiLearnStartCount = midi.cc_event_count;
        }

        ig.igSameLine();
        if (ig.igCheckbox("Inv##invert_" ++ field_name, &binding.invert))
            saveBindingsOrLog();

        ig.igSameLine();
        if (ig.igCheckbox("Rel##relative_" ++ field_name, &binding.relative)) {
            midiRelativeValues[i] = 0;
            saveBindingsOrLog();
        }

        if (binding.relative) {
            ig.igIndent();
            defer ig.igUnindent();
            ig.igPushItemWidth(120);
            defer ig.igPopItemWidth();

            _ = ig.igSliderFloat("sensitivity##sens_" ++ field_name, &binding.sensitivity, 0.001, 0.2);
            if (ig.igIsItemDeactivatedAfterEdit()) saveBindingsOrLog();

            if (!std.mem.eql(u8, field_name, "throttle")) {
                _ = ig.igSliderFloat("return /s##ret_" ++ field_name, &binding.return_speed, 0, 10);
                if (ig.igIsItemDeactivatedAfterEdit()) saveBindingsOrLog();
            }
        }
    }
}

fn drawMidiInputs(strbuf: []u8) void {
    drawMidiBindings(strbuf);

    ig.igSeparatorText("Controls (CC)");
    ig.igPushItemWidth(110);
    defer ig.igPopItemWidth();

    var any_cc = false;
    for (0..128) |i| {
        if (!midi.cc_seen[i]) continue;
        any_cc = true;

        const cc: u8 = @intCast(i);
        const is_last = midi.last_cc == cc;
        const label = std.fmt.bufPrintSentinel(strbuf, "{s}CC {} ch {}{s}{s}##cc{}", .{
            if (is_last) "> " else "  ",
            cc,
            midi.cc_channel[i],
            if (midiBoundAxis(cc) != null) " -> " else "",
            midiBoundAxis(cc) orelse "",
            cc,
        }, 0) catch continue;

        var value: c_int = midi.cc_values[i];
        _ = ig.igSliderInt(label.ptr, &value, 0, 127);
    }
    if (!any_cc) ig.igTextDisabled("Move a fader or knob...");

    ig.igSeparatorText("Buttons (notes)");

    var any_note = false;
    for (0..128) |i| {
        if (!midi.note_seen[i]) continue;
        any_note = true;

        const note: u8 = @intCast(i);
        const label = std.fmt.bufPrintSentinel(strbuf, "{s}Note {} ch {}: {s}", .{
            if (midi.last_note == note) "> " else "  ",
            note,
            midi.note_channel[i],
            if (midi.note_values[i] > 0) "down" else "up",
        }, 0) catch continue;

        ig.igText("%s", label.ptr);
    }
    if (!any_note) ig.igTextDisabled("Press a button...");
}

// MARK: cleanup()
export fn cleanup() void {
    if (!state.break_after_backend_query) {
        std.log.debug("Cleanup!", .{});

        midi.deinit();

        asset_block.deinit(state.gpa.allocator());
        _ = state.gpa.deinit();

        sg.shutdown();
        phy.deinit();
    }
}

// MARK: Config

fn eql(left: []const u8, right: []const u8) bool {
    return std.mem.eql(u8, left, right);
}

fn find(haystack: []const u8, needle: []const u8) ?usize {
    return std.mem.indexOf(u8, haystack, needle);
}

fn processConfigLine(key: []const u8, value: []const u8) !void {
    const field_names = @typeInfo(AxisBindings).@"struct".field_names;

    if (find(key, "_")) |cati| {
        const category = key[0..cati];
        const afterCat = key[cati + 1 ..];

        if (eql(category, "axis")) {
            if (find(afterCat, "_")) |axisi| {
                const actionName = afterCat[0..axisi];

                inline for (field_names) |field_name| {
                    if (eql(actionName, field_name)) {
                        const suffix = afterCat[axisi + 1 ..];

                        if (eql(suffix, "id")) {
                            @field(axisBindings, field_name).id = try std.fmt.parseInt(u8, value, 10);
                        } else if (eql(suffix, "deadzone")) {
                            @field(axisBindings, field_name).deadzone = try std.fmt.parseFloat(f32, value);
                        }
                    }
                }
            }
        } else if (eql(category, "midi")) {
            if (find(afterCat, "_")) |axisi| {
                const actionName = afterCat[0..axisi];
                const suffix = afterCat[axisi + 1 ..];

                inline for (@typeInfo(MidiBindings).@"struct".field_names) |field_name| {
                    if (eql(actionName, field_name)) {
                        const binding = &@field(midiBindings, field_name);
                        if (eql(suffix, "cc")) {
                            binding.cc = try std.fmt.parseInt(u7, value, 10);
                        } else if (eql(suffix, "deadzone")) {
                            binding.deadzone = try std.fmt.parseFloat(f32, value);
                        } else if (eql(suffix, "invert")) {
                            binding.invert = eql(value, "true") or eql(value, "1");
                        } else if (eql(suffix, "relative")) {
                            binding.relative = eql(value, "true") or eql(value, "1");
                        } else if (eql(suffix, "sensitivity")) {
                            binding.sensitivity = try std.fmt.parseFloat(f32, value);
                        } else if (eql(suffix, "return_speed")) {
                            binding.return_speed = try std.fmt.parseFloat(f32, value);
                        }
                    }
                }
            }
        } else if (eql(category, "key")) {
            var buff = std.mem.zeroes([32]u8);
            const val = std.ascii.upperString(&buff, value);

            const keycode = std.meta.stringToEnum(sapp.Keycode, val) orelse sapp.Keycode.INVALID;

            if (keycode == .INVALID) {
                std.log.err("Bad keycode string for '{s}'. '{s}' key doesn't exist", .{ afterCat, val });
            }

            const inputMapDecls = @typeInfo(InputMap).@"struct".decl_names;

            var found = false;
            inline for (inputMapDecls) |decl_name| {
                if (eql(decl_name, afterCat)) {
                    @field(InputMap, decl_name) = keycode;
                    found = true;
                }
            }

            if (!found) {
                std.log.err("Binding '{s}' not found", .{afterCat});
            }
        }
    }
}

fn saveBindingsOrLog() void {
    saveBindings() catch |err| std.log.err("Failed to save " ++ bindingsPath ++ ": {}", .{err});
}

/// Rewrites bindings.ini from the current gamepad, keyboard and MIDI bindings.
fn saveBindings() !void {
    const file = try std.Io.Dir.cwd().createFile(io, bindingsPath, .{});
    defer file.close(io);

    var buff: [1024]u8 = undefined;
    var file_writer = file.writer(io, &buff);
    const w = &file_writer.interface;

    inline for (@typeInfo(AxisBindings).@"struct".field_names) |field_name| {
        const axis = @field(axisBindings, field_name);
        try w.print("axis_{s}_id = {}\n", .{ field_name, axis.id });
        try w.print("axis_{s}_deadzone = {d}\n", .{ field_name, axis.deadzone });
    }
    try w.writeAll("\n");

    inline for (@typeInfo(InputMap).@"struct".decl_names) |decl_name| {
        var name_buff: [32]u8 = undefined;
        const key_name = std.ascii.lowerString(&name_buff, @tagName(@field(InputMap, decl_name)));
        try w.print("key_{s} = {s}\n", .{ decl_name, key_name });
    }
    try w.writeAll("\n");

    inline for (midi_axis_names) |field_name| {
        const axis = @field(midiBindings, field_name);
        try w.print("midi_{s}_cc = {}\n", .{ field_name, axis.cc });
        try w.print("midi_{s}_deadzone = {d}\n", .{ field_name, axis.deadzone });
        try w.print("midi_{s}_invert = {}\n", .{ field_name, axis.invert });
        try w.print("midi_{s}_relative = {}\n", .{ field_name, axis.relative });
        try w.print("midi_{s}_sensitivity = {d}\n", .{ field_name, axis.sensitivity });
        try w.print("midi_{s}_return_speed = {d}\n", .{ field_name, axis.return_speed });
    }

    try w.flush();
}

fn saveConfig() !void {
    if (std.Io.Dir.cwd().createFile(io, configPath, .{})) |file| {
        defer file.close(io);

        var buff = std.mem.zeroes([1024]u8);
        var writer = file.writer(io, &buff);

        _ = try ini.saveStruct(configData, &writer);

        try writer.flush();
    } else |err| {
        return err;
    }
}

fn loadConfig() !void {
    if (std.Io.Dir.cwd().openFile(io, configPath, .{})) |file| {
        defer file.close(io);

        var buff = std.mem.zeroes([1024]u8);
        var reader = file.reader(io, &buff);

        try ini.loadStruct(&configData, &reader.interface, null);
    } else |err| {
        switch (err) {
            error.FileNotFound => {
                std.log.info(configPath ++ " not found, using defaults", .{});
            },
            else => return err,
        }
    }
}

// MARK: main()
pub fn main(main_init: std.process.Init) !void {
    var window_args = struct {
        fullscreen: bool = false,
    }{};

    io = main_init.io;

    {
        var args = main_init.minimal.args.iterate();

        var stdout_buffer: [1024]u8 = undefined;
        var stdout_file_writer = std.Io.File.stdout().writer(io, &stdout_buffer);
        const stdout = &stdout_file_writer.interface;

        while (args.next()) |arg| {
            if (eql(arg, "-f") or eql(arg, "--fullscreen")) {
                window_args.fullscreen = true;
            }
            if (eql(arg, "-h") or eql(arg, "--help")) {
                _ = try stdout.write(
                    \\ DroneSim - A little FPV racing simulator
                    \\      -f --fullscreen   - start in fullscreen
                    \\
                );
                return;
            }
            if (eql(arg, "--backend")) {
                state.break_after_backend_query = true;
            }
        }
    }

    // bindings ini
    {
        const fileOrErr = std.Io.Dir.cwd().openFile(io, bindingsPath, .{});

        if (fileOrErr) |file| {
            defer file.close(io);

            var buff: [1024]u8 = undefined;
            var reader = file.readerStreaming(io, &buff);
            var iniIter = ini.EntryReader{ .reader = &reader.interface };

            while (iniIter.next()) |res| {
                try processConfigLine(res.key, res.value);
            }
        } else |err| {
            switch (err) {
                error.FileNotFound => {
                    std.log.info(bindingsPath ++ " not found, using defaults", .{});
                },
                else => return err,
            }
        }
    }

    try loadConfig();

    sapp.run(.{
        .init_cb = init,
        .frame_cb = frame,
        .cleanup_cb = cleanup,
        .event_cb = input,
        .width = 800,
        .height = 600,
        .fullscreen = window_args.fullscreen,
        .sample_count = 4,
        .icon = .{ .sokol_default = true },
        .window_title = "DroneSim",
        .logger = .{ .func = slog.func },
    });
}

test {
    _ = ini;
}
