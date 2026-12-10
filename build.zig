const std = @import("std");
const cimgui = @import("cimgui");

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{});
    const optimize = b.standardOptimizeOption(.{});

    const dep_sokol = b.dependency("sokol", .{
        .target = target,
        .optimize = optimize,
        .with_sokol_imgui = true,
    });

    const dep_zphysics = b.dependency("zphysics", .{});

    const dep_cimgui = b.dependency("cimgui", .{
        .target = target,
        .optimize = optimize,
    });

    const cimgui_conf = cimgui.getConfig(false);

    const sokol_clib = dep_sokol.artifact("sokol_clib");
    sokol_clib.root_module.addIncludePath(dep_cimgui.path(cimgui_conf.include_dir));

    const dep_zgltf = b.dependency("zgltf", .{});
    const dep_zigimg = b.dependency("zigimg", .{ .target = target, .optimize = optimize });

    const gamepad_dep = b.dependency("libstem_gamepad", .{ .target = target, .optimize = optimize });
    const gamepad_c = b.addTranslateC(.{
        .root_source_file = gamepad_dep.path("source/gamepad/Gamepad.h"),
        .target = target,
        .optimize = optimize,
    });

    // MIDI input via the ALSA sequencer (Linux only)
    const midi_enabled = target.result.os.tag == .linux;
    const build_options = b.addOptions();
    build_options.addOption(bool, "midi_enabled", midi_enabled);

    const exe = b.addExecutable(.{
        .name = "dronesim",
        .root_module = b.createModule(.{ .root_source_file = b.path("src/main.zig"), .target = target, .optimize = optimize, .imports = &.{
            .{
                .name = "sokol",
                .module = dep_sokol.module("sokol"),
            },
            .{
                .name = cimgui_conf.module_name,
                .module = dep_cimgui.module(cimgui_conf.module_name),
            },
            .{
                .name = "zphysics",
                .module = dep_zphysics.module("root"),
            },
            .{
                .name = "zgltf",
                .module = dep_zgltf.module("zgltf"),
            },
            .{
                .name = "zigimg",
                .module = dep_zigimg.module("zigimg"),
            },
            .{
                .name = "gamepad_c",
                .module = gamepad_c.createModule(),
            },
            .{
                .name = "build_options",
                .module = build_options.createModule(),
            },
        } }),
    });

    exe.root_module.linkLibrary(dep_zphysics.artifact("joltc"));

    exe.root_module.linkLibrary(gamepad_dep.artifact("stem_gamepad"));

    if (midi_enabled) {
        const alsa_c = b.addTranslateC(.{
            .root_source_file = b.path("src/c/alsa.h"),
            .target = target,
            .optimize = optimize,
        });
        exe.root_module.addImport("alsa_c", alsa_c.createModule());
        exe.root_module.linkSystemLibrary("asound", .{});
    }

    b.installArtifact(exe);

    const run_step = b.step("run", "Run the app");

    const run_cmd = b.addRunArtifact(exe);
    run_step.dependOn(&run_cmd.step);

    run_cmd.step.dependOn(b.getInstallStep());

    run_cmd.addPassthruArgs();

    const exe_tests = b.addTest(.{
        .root_module = exe.root_module,
    });

    const run_exe_tests = b.addRunArtifact(exe_tests);

    const test_step = b.step("test", "Run tests");
    test_step.dependOn(&run_exe_tests.step);
}
