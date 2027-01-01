/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.lib.physics;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_BYTE;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_FLOAT;
import static java.lang.foreign.ValueLayout.JAVA_INT;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SegmentAllocator;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;

/**
 * Draws a MuJoCo model on the graphics card, without a window, exactly like MuJoCo's own {@code
 * render} program does.
 *
 * <p>That program would be simpler to use, but it can only draw one moment each time it starts, which
 * takes most of a second. This draws a picture in a few milliseconds.
 *
 * <p>The steps are copied from RenderFilament() in {@code sample/render.cc}, which comes with MuJoCo.
 * It uses MuJoCo's second library, mujoco_filament. The offsets are from physics/mujoco_layout.py and,
 * as in {@link MuJoCo}, right for only one version.
 */
final class FilmRenderer {
    /** One picture's camera, in meters and degrees, defined the way MuJoCo does. */
    record View(double x, double y, double z, double distance, double azimuth, double elevation) {}

    // Offsets into structs, from physics/mujoco_layout.py
    private static final long CAMERA_LOOKAT = 16;
    private static final long CAMERA_DISTANCE = 40;
    private static final long CAMERA_AZIMUTH = 48;
    private static final long CAMERA_ELEVATION = 56;
    private static final long GL_CAMERA_SIZE = 100;
    private static final long CONFIG_GRAPHICS_API = 0;
    private static final long TARGET_WIDTH = 0;
    private static final long TARGET_HEIGHT = 4;
    private static final long TARGET_COLOR_FORMAT = 8;
    private static final long TARGET_DEPTH_FORMAT = 12;
    private static final long REQUEST_SCENE = 0;
    private static final long REQUEST_CAMERA = 8;
    private static final long REQUEST_WIDTH = 116;
    private static final long REQUEST_HEIGHT = 120;
    private static final long REQUEST_TARGET = 128;
    private static final long READ_TARGET = 0;
    private static final long READ_OUTPUT = 8;
    private static final long READ_NUM_BYTES = 16;

    // Values of C enums
    private static final int OPENGL = 1;
    private static final int FORMAT_RGB8 = 2;
    private static final int FORMAT_DEPTH32F = 5;

    // Much more than any of the structs and C++ objects below need. The largest is under 400 bytes
    private static final long PLENTY = 16_384;

    private final Arena arena = Arena.ofAuto();
    private final MuJoCo mujoco;
    private final int width;
    private final int height;

    private final MethodHandle toGlCamera;
    private final MethodHandle updateLights;
    private final MethodHandle updateShapes;
    private final MethodHandle render;
    private final MethodHandle waitForFrame;

    private final MemorySegment context;
    private final MemorySegment lights = arena.allocate(PLENTY, 16);
    private final MemorySegment shapes = arena.allocate(PLENTY, 16);
    private final MemorySegment camera = arena.allocate(PLENTY, 16);
    private final MemorySegment request = arena.allocate(PLENTY, 16);
    private final MemorySegment readRequest = arena.allocate(PLENTY, 16);
    private final MemorySegment pixels;

    /**
     * Prepares to draw. What this uses on the graphics card is freed when the program ends.
     *
     * @param library path of the MuJoCo library; mujoco_filament must be in the same folder
     * @param mujoco the model to draw. Colors must not change anymore, only positions.
     * @param width width of the pictures in pixels
     * @param height height of the pictures in pixels
     */
    FilmRenderer(Path library, MuJoCo mujoco, int width, int height) {
        this.mujoco = mujoco;
        this.width = width;
        this.height = height;
        Path drawingLibrary =
                library.resolveSibling(library.getFileName().toString().replace("mujoco", "mujoco_filament"));
        if (!Files.exists(drawingLibrary)) {
            throw new IllegalStateException("Can't draw without MuJoCo's drawing library: " + drawingLibrary);
        }
        SymbolLookup core = SymbolLookup.libraryLookup(library, Arena.global());
        SymbolLookup drawing = SymbolLookup.libraryLookup(drawingLibrary, Arena.global());
        MemorySegment model = mujoco.modelPointer();

        MemorySegment config = struct(drawing, "mjrf_defaultContextConfig");
        config.set(JAVA_INT, CONFIG_GRAPHICS_API, OPENGL);
        context = pointer(drawing, "mjrf_createContext", config);
        MemorySegment scene = pointer(drawing, "mjrf_createScene", context, struct(drawing, "mjrf_defaultSceneParams"));
        run(drawing, "mjrf_configureSceneFromModel", scene, model);

        // These are C++ classes, so their functions have odd names that depend on the compiler: the
        // first is for Windows and the second for Linux and Mac. A constructor's first argument is
        // the memory to build the object in.
        MemorySegment resources = arena.allocate(PLENTY, 16);
        run(
                drawing,
                cppName(
                        "??0ModelResources@mujoco@@QEAA@PEBUmjModel_@@PEAUmjrfContext_@@@Z",
                        "_ZN6mujoco14ModelResourcesC1EPK8mjModel_P12mjrfContext_"),
                resources,
                model,
                context);
        run(
                drawing,
                cppName(
                        "??0ModelLights@mujoco@@QEAA@PEAUmjrfScene_@@PEAVModelResources@1@@Z",
                        "_ZN6mujoco11ModelLightsC1EP10mjrfScene_PNS_14ModelResourcesE"),
                lights,
                scene,
                resources);
        run(
                drawing,
                cppName(
                        "??0ModelRenderables@mujoco@@QEAA@PEAUmjrfScene_@@PEAVModelResources@1@@Z",
                        "_ZN6mujoco16ModelRenderablesC1EP10mjrfScene_PNS_14ModelResourcesE"),
                shapes,
                scene,
                resources);
        updateLights = MuJoCo.bind(
                drawing,
                cppName(
                        "?Update@ModelLights@mujoco@@QEAAXPEBUmjData_@@@Z",
                        "_ZN6mujoco11ModelLights6UpdateEPK7mjData_"),
                FunctionDescriptor.ofVoid(ADDRESS, ADDRESS));
        updateShapes = MuJoCo.bind(
                drawing,
                cppName(
                        "?Update@ModelRenderables@mujoco@@QEAAXPEBUmjData_@@@Z",
                        "_ZN6mujoco16ModelRenderables6UpdateEPK7mjData_"),
                FunctionDescriptor.ofVoid(ADDRESS, ADDRESS));

        MemorySegment targetConfig = struct(drawing, "mjrf_defaultRenderTargetConfig");
        targetConfig.set(JAVA_INT, TARGET_WIDTH, width);
        targetConfig.set(JAVA_INT, TARGET_HEIGHT, height);
        targetConfig.set(JAVA_INT, TARGET_COLOR_FORMAT, FORMAT_RGB8);
        targetConfig.set(JAVA_INT, TARGET_DEPTH_FORMAT, FORMAT_DEPTH32F);
        MemorySegment target = pointer(drawing, "mjrf_createRenderTarget", context, targetConfig);

        run(drawing, "mjrf_defaultRenderRequest", request);
        request.set(ADDRESS, REQUEST_SCENE, scene);
        request.set(JAVA_INT, REQUEST_WIDTH, width);
        request.set(JAVA_INT, REQUEST_HEIGHT, height);
        request.set(ADDRESS, REQUEST_TARGET, target);

        pixels = arena.allocate(3L * width * height);
        run(drawing, "mjrf_defaultReadRequest", readRequest);
        readRequest.set(ADDRESS, READ_TARGET, target);
        readRequest.set(ADDRESS, READ_OUTPUT, pixels);
        readRequest.set(JAVA_LONG, READ_NUM_BYTES, pixels.byteSize());

        run(core, "mjv_defaultFreeCamera", model, camera);
        toGlCamera = MuJoCo.bind(
                core,
                "mjv_camera2GLCamera",
                FunctionDescriptor.of(
                        MemoryLayout.structLayout(MemoryLayout.sequenceLayout(GL_CAMERA_SIZE / 4, JAVA_FLOAT)),
                        ADDRESS,
                        ADDRESS,
                        ADDRESS));
        render = MuJoCo.bind(
                drawing,
                "mjrf_render",
                FunctionDescriptor.of(JAVA_LONG, ADDRESS, ADDRESS, JAVA_INT, ADDRESS, JAVA_INT));
        waitForFrame = MuJoCo.bind(drawing, "mjrf_waitForFrame", FunctionDescriptor.ofVoid(ADDRESS, JAVA_LONG));
    }

    /**
     * Draws the model as it is now.
     *
     * @param view where to look from
     * @return the pixels, row by row from the top left, each as 0xRRGGBB
     */
    int[] draw(View view) {
        camera.setAtIndex(JAVA_DOUBLE, CAMERA_LOOKAT / 8, view.x);
        camera.setAtIndex(JAVA_DOUBLE, CAMERA_LOOKAT / 8 + 1, view.y);
        camera.setAtIndex(JAVA_DOUBLE, CAMERA_LOOKAT / 8 + 2, view.z);
        camera.set(JAVA_DOUBLE, CAMERA_DISTANCE, view.distance);
        camera.set(JAVA_DOUBLE, CAMERA_AZIMUTH, view.azimuth);
        camera.set(JAVA_DOUBLE, CAMERA_ELEVATION, view.elevation);

        MemorySegment data = mujoco.dataPointer();
        MuJoCo.call(updateLights, lights, data);
        MuJoCo.call(updateShapes, shapes, data);
        try (Arena temporary = Arena.ofConfined()) {
            MemorySegment glCamera = (MemorySegment)
                    MuJoCo.call(toGlCamera, (SegmentAllocator) temporary, mujoco.modelPointer(), data, camera);
            MemorySegment.copy(glCamera, 0, request, REQUEST_CAMERA, GL_CAMERA_SIZE);
        }
        long frame = (long) MuJoCo.call(render, context, request, 1, readRequest, 1);
        MuJoCo.call(waitForFrame, context, frame);

        byte[] bytes = pixels.toArray(JAVA_BYTE);
        int[] colors = new int[width * height];
        for (int i = 0; i < colors.length; i++) {
            colors[i] = (bytes[3 * i] & 255) << 16 | (bytes[3 * i + 1] & 255) << 8 | (bytes[3 * i + 2] & 255);
        }
        return colors;
    }

    private static String cppName(String windows, String others) {
        return System.getProperty("os.name").startsWith("Windows") ? windows : others;
    }

    /** Makes a struct and lets MuJoCo fill in its default values. */
    private MemorySegment struct(SymbolLookup symbols, String defaultsFunction) {
        MemorySegment struct = arena.allocate(PLENTY, 16);
        run(symbols, defaultsFunction, struct);
        return struct;
    }

    /** Calls a function that takes only pointers and returns nothing. */
    private static void run(SymbolLookup symbols, String name, Object... pointers) {
        MuJoCo.call(MuJoCo.bind(symbols, name, FunctionDescriptor.ofVoid(addresses(pointers.length))), pointers);
    }

    /** Calls a function that takes only pointers and returns one. */
    private static MemorySegment pointer(SymbolLookup symbols, String name, Object... pointers) {
        MemorySegment result = (MemorySegment) MuJoCo.call(
                MuJoCo.bind(symbols, name, FunctionDescriptor.of(ADDRESS, addresses(pointers.length))), pointers);
        if (result.equals(MemorySegment.NULL)) {
            throw new IllegalStateException(name + " failed. Drawing needs a graphics card with OpenGL 4.1 or newer");
        }
        return result;
    }

    private static MemoryLayout[] addresses(int count) {
        MemoryLayout[] layouts = new MemoryLayout[count];
        Arrays.fill(layouts, ADDRESS);
        return layouts;
    }
}
