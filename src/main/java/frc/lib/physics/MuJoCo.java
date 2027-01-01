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
import static java.lang.foreign.ValueLayout.JAVA_INT;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.SymbolLookup;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;

/**
 * The few MuJoCo C functions and struct fields that {@link PhysicsWorld} needs, called straight from
 * Java. Nothing else in the library should use this class.
 *
 * <p>MuJoCo is a C library. Instead of a JNI wrapper that must be compiled for every platform, this
 * uses Java's built-in foreign function API, so MuJoCo's own prebuilt library is all we need.
 *
 * <p>The struct offsets below are only right for one MuJoCo version. To change version, run {@code
 * physics/mujoco_layout.py} on the new headers and update {@link #VERSION} and the offsets together.
 *
 * <p>Not thread-safe: MuJoCo itself isn't. {@link PhysicsWorld} does the locking.
 */
final class MuJoCo implements AutoCloseable {
    /** The value of mj_version() for the release the offsets were computed from: 4.2.0. */
    private static final int VERSION = 4_002_000;

    // Offsets into mjModel, from physics/mujoco_layout.py
    private static final long MODEL_NQ = 0;
    private static final long MODEL_NV = 8;
    private static final long MODEL_NU = 16;
    private static final long MODEL_NBODY = 48;
    private static final long MODEL_NJNT = 88;
    private static final long MODEL_NGEOM = 136;
    private static final long MODEL_BODY_ROOTID = 1856;
    private static final long MODEL_BODY_POS = 1952;
    private static final long MODEL_BODY_MASS = 1984;
    private static final long MODEL_BODY_SUBTREEMASS = 1992;
    private static final long MODEL_JNT_TYPE = 2144;
    private static final long MODEL_JNT_QPOSADR = 2152;
    private static final long MODEL_JNT_DOFADR = 2160;
    private static final long MODEL_BODY_GEOMADR = 1928;
    private static final long MODEL_GEOM_CONTYPE = 2480;
    private static final long MODEL_GEOM_CONAFFINITY = 2488;
    private static final long MODEL_GEOM_BODYID = 2504;
    private static final long MODEL_JNT_BODYID = 2168;
    private static final long MODEL_DOF_FRICTIONLOSS = 2376;
    private static final long MODEL_GEOM_FRICTION = 2624;
    private static final long MODEL_ACTUATOR_TRNID = 5008;
    private static final long MODEL_SENSOR_ADR = 5280;

    // Offsets into mjData, from physics/mujoco_layout.py
    private static final long DATA_NCON = 160560;
    private static final long DATA_TIME = 160656;
    private static final long DATA_QPOS = 160696;
    private static final long DATA_QVEL = 160704;
    private static final long DATA_CTRL = 160752;
    private static final long DATA_SENSORDATA = 160824;
    private static final long DATA_XPOS = 160856;
    private static final long DATA_XQUAT = 160864;
    private static final long DATA_ACTUATOR_LENGTH = 161184;
    private static final long DATA_ACTUATOR_VELOCITY = 161320;
    private static final long DATA_CONTACT = 161528;

    // Size of an mjContact, and where in it the ids of the two geoms are
    private static final long CONTACT_SIZE = 320;
    private static final long CONTACT_GEOMS = 276;

    // mjtObj values
    static final int BODY = 1;
    static final int JOINT = 3;
    static final int GEOM = 5;
    static final int ACTUATOR = 19;
    static final int SENSOR = 20;

    // mjtState values
    private static final int STATE_QPOS = 1 << 1;
    private static final int STATE_QVEL = 1 << 2;

    private static final int FREE_JOINT = 0;
    private static final int ERROR_LENGTH = 1024;

    private final Arena arena = Arena.ofShared();
    private final MethodHandle step;
    private final MethodHandle forward;
    private final MethodHandle ray;
    private final MethodHandle threadPool;
    private final MethodHandle nameToId;
    private final MethodHandle idToName;
    private final MethodHandle resetData;
    private final MethodHandle deleteData;
    private final MethodHandle deleteModel;

    private final MemorySegment model;
    private final MemorySegment data;

    // Views of the arrays inside mjData. MuJoCo allocates them once, so they never move.
    private final MemorySegment qpos;
    private final MemorySegment qvel;
    private final MemorySegment ctrl;
    private final MemorySegment xpos;
    private final MemorySegment xquat;
    private final MemorySegment actuatorLength;
    private final MemorySegment actuatorVelocity;
    private final MemorySegment jointQposAddress;
    private final MemorySegment jointDofAddress;
    private final MemorySegment jointType;
    private final MemorySegment bodyPosition;
    private final MemorySegment bodyMass;
    private final MemorySegment bodySubtreeMass;
    private final MemorySegment bodyFirstGeom;
    private final MemorySegment geomContype;
    private final MemorySegment geomAffinity;

    /**
     * Loads the MuJoCo library and a model.
     *
     * @param library path of mujoco.dll, libmujoco.so or libmujoco.dylib
     * @param modelXml path of the MJCF (XML) model
     */
    MuJoCo(Path library, Path modelXml) {
        SymbolLookup symbols = SymbolLookup.libraryLookup(library, arena);
        int version = (int) call(bind(symbols, "mj_version", FunctionDescriptor.of(JAVA_INT)));
        if (version != VERSION) {
            throw new IllegalStateException(
                    "MuJoCo version " + version + " found, but this code only works with " + VERSION);
        }

        step = bind(symbols, "mj_step", FunctionDescriptor.ofVoid(ADDRESS, ADDRESS));
        forward = bind(symbols, "mj_forward", FunctionDescriptor.ofVoid(ADDRESS, ADDRESS));
        resetData = bind(symbols, "mj_resetData", FunctionDescriptor.ofVoid(ADDRESS, ADDRESS));
        ray = bind(
                symbols,
                "mj_ray",
                FunctionDescriptor.of(
                        JAVA_DOUBLE,
                        ADDRESS,
                        ADDRESS,
                        ADDRESS,
                        ADDRESS,
                        ADDRESS,
                        JAVA_BYTE,
                        JAVA_INT,
                        ADDRESS,
                        ADDRESS));
        threadPool = bind(symbols, "mju_threadpool", FunctionDescriptor.ofVoid(ADDRESS, JAVA_INT));
        nameToId = bind(symbols, "mj_name2id", FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT, ADDRESS));
        idToName = bind(symbols, "mj_id2name", FunctionDescriptor.of(ADDRESS, ADDRESS, JAVA_INT, JAVA_INT));
        deleteData = bind(symbols, "mj_deleteData", FunctionDescriptor.ofVoid(ADDRESS));
        deleteModel = bind(symbols, "mj_deleteModel", FunctionDescriptor.ofVoid(ADDRESS));

        try (Arena temporary = Arena.ofConfined()) {
            MemorySegment error = temporary.allocate(ERROR_LENGTH);
            MemorySegment loaded = (MemorySegment) call(
                    bind(symbols, "mj_loadXML", FunctionDescriptor.of(ADDRESS, ADDRESS, ADDRESS, ADDRESS, JAVA_INT)),
                    temporary.allocateFrom(modelXml.toString()),
                    MemorySegment.NULL,
                    error,
                    ERROR_LENGTH);
            if (loaded.equals(MemorySegment.NULL)) {
                throw new IllegalArgumentException("Could not load " + modelXml + ": " + error.getString(0));
            }
            model = loaded.reinterpret(MODEL_SENSOR_ADR + ADDRESS.byteSize(), arena, null);
        }
        data = ((MemorySegment) call(bind(symbols, "mj_makeData", FunctionDescriptor.of(ADDRESS, ADDRESS)), model))
                .reinterpret(DATA_CONTACT + ADDRESS.byteSize(), arena, null);

        long numPositions = size(MODEL_NQ);
        long numVelocities = size(MODEL_NV);
        checkLayout(symbols, numPositions, numVelocities);

        qpos = array(data, DATA_QPOS, JAVA_DOUBLE, numPositions);
        qvel = array(data, DATA_QVEL, JAVA_DOUBLE, numVelocities);
        ctrl = array(data, DATA_CTRL, JAVA_DOUBLE, size(MODEL_NU));
        xpos = array(data, DATA_XPOS, JAVA_DOUBLE, 3 * size(MODEL_NBODY));
        xquat = array(data, DATA_XQUAT, JAVA_DOUBLE, 4 * size(MODEL_NBODY));
        actuatorLength = array(data, DATA_ACTUATOR_LENGTH, JAVA_DOUBLE, size(MODEL_NU));
        actuatorVelocity = array(data, DATA_ACTUATOR_VELOCITY, JAVA_DOUBLE, size(MODEL_NU));
        jointType = array(model, MODEL_JNT_TYPE, JAVA_INT, size(MODEL_NJNT));
        jointQposAddress = array(model, MODEL_JNT_QPOSADR, JAVA_INT, size(MODEL_NJNT));
        jointDofAddress = array(model, MODEL_JNT_DOFADR, JAVA_INT, size(MODEL_NJNT));
        bodyPosition = array(model, MODEL_BODY_POS, JAVA_DOUBLE, 3 * size(MODEL_NBODY));
        bodyMass = array(model, MODEL_BODY_MASS, JAVA_DOUBLE, size(MODEL_NBODY));
        bodySubtreeMass = array(model, MODEL_BODY_SUBTREEMASS, JAVA_DOUBLE, size(MODEL_NBODY));
        bodyFirstGeom = array(model, MODEL_BODY_GEOMADR, JAVA_INT, size(MODEL_NBODY));
        geomContype = array(model, MODEL_GEOM_CONTYPE, JAVA_INT, size(MODEL_NGEOM));
        geomAffinity = array(model, MODEL_GEOM_CONAFFINITY, JAVA_INT, size(MODEL_NGEOM));
        forward();
    }

    /** Asks MuJoCo for sizes we also read ourselves. A wrong offset would crash the JVM later. */
    private void checkLayout(SymbolLookup symbols, long numPositions, long numVelocities) {
        MethodHandle stateSize = bind(symbols, "mj_stateSize", FunctionDescriptor.of(JAVA_INT, ADDRESS, JAVA_INT));
        if ((int) call(stateSize, model, STATE_QPOS) != numPositions
                || (int) call(stateSize, model, STATE_QVEL) != numVelocities) {
            throw new IllegalStateException("MuJoCo struct offsets are wrong; rerun physics/mujoco_layout.py");
        }
    }

    /** Advances the simulation by one timestep of the model. */
    void step() {
        call(step, model, data);
    }

    /** Makes steps use this many threads besides the caller's. Results stay exactly the same. */
    void setExtraThreads(int count) {
        call(threadPool, data, count);
    }

    /** Recomputes everything that depends on positions, without advancing time. */
    void forward() {
        call(forward, model, data);
    }

    /** Puts everything back where the model file has it. */
    void reset() {
        call(resetData, model, data);
        forward();
    }

    /**
     * Looks up an object by name.
     *
     * @return the object's id, or -1 if there is none with that name
     */
    int id(int type, String name) {
        try (Arena temporary = Arena.ofConfined()) {
            return (int) call(nameToId, model, type, temporary.allocateFrom(name));
        }
    }

    /** Returns the name of an object, or an empty string if it has none. */
    String name(int type, int id) {
        MemorySegment name = (MemorySegment) call(idToName, model, type, id);
        return name.equals(MemorySegment.NULL)
                ? ""
                : name.reinterpret(Long.MAX_VALUE).getString(0);
    }

    int jointCount() {
        return (int) size(MODEL_NJNT);
    }

    double time() {
        return data.get(JAVA_DOUBLE, DATA_TIME);
    }

    int contactCount() {
        return data.get(JAVA_INT, DATA_NCON);
    }

    /** Returns one of the two geoms (shapes) that touch in a contact: side 0 or 1. */
    int contactGeom(int contact, int side) {
        // Unlike the other arrays, this one can move between steps
        return data.get(ADDRESS, DATA_CONTACT)
                .reinterpret(CONTACT_SIZE * contactCount())
                .get(JAVA_INT, CONTACT_SIZE * contact + CONTACT_GEOMS + side * JAVA_INT.byteSize());
    }

    /**
     * Follows a straight line until it hits something.
     *
     * @return the geom (shape) that is hit first, or -1 if nothing is before the end of the line
     */
    int firstGeomBetween(double[] from, double[] to) {
        try (Arena temporary = Arena.ofConfined()) {
            MemorySegment geom = temporary.allocate(JAVA_INT);
            double distance = (double) call(
                    ray,
                    model,
                    data,
                    temporary.allocateFrom(JAVA_DOUBLE, from),
                    temporary.allocateFrom(JAVA_DOUBLE, to[0] - from[0], to[1] - from[1], to[2] - from[2]),
                    MemorySegment.NULL, // Shapes of every group
                    (byte) 1, // Things that can't move count too
                    -1, // Leave no body out
                    geom,
                    MemorySegment.NULL);
            // MuJoCo measures in lengths of the line, and gives -1 for nothing
            return distance >= 0.0 && distance <= 1.0 ? geom.get(JAVA_INT, 0) : -1;
        }
    }

    /** Returns the outermost body that a geom is part of, e.g. the robot for one of its wheels. */
    int outermostBody(int geom) {
        int body = model.get(ADDRESS, MODEL_GEOM_BODYID)
                .reinterpret(4L * (geom + 1))
                .getAtIndex(JAVA_INT, geom);
        return model.get(ADDRESS, MODEL_BODY_ROOTID)
                .reinterpret(4L * (body + 1))
                .getAtIndex(JAVA_INT, body);
    }

    double bodyPosition(int body, int axis) {
        return xpos.getAtIndex(JAVA_DOUBLE, 3L * body + axis);
    }

    /** Where the model file puts a body, relative to the one it is part of. */
    double modelPosition(int body, int axis) {
        return bodyPosition.getAtIndex(JAVA_DOUBLE, 3L * body + axis);
    }

    /** One component (w, x, y, z) of a body's orientation. */
    double bodyQuaternion(int body, int component) {
        return xquat.getAtIndex(JAVA_DOUBLE, 4L * body + component);
    }

    void setControl(int actuator, double value) {
        ctrl.setAtIndex(JAVA_DOUBLE, actuator, value);
    }

    /** The reading of a sensor that has only one number, e.g. a touch sensor. */
    double sensorValue(int sensor) {
        int address = model.get(ADDRESS, MODEL_SENSOR_ADR)
                .reinterpret(JAVA_INT.byteSize() * (sensor + 1L))
                .getAtIndex(JAVA_INT, sensor);
        return data.get(ADDRESS, DATA_SENSORDATA)
                .reinterpret(JAVA_DOUBLE.byteSize() * (address + 1L))
                .getAtIndex(JAVA_DOUBLE, address);
    }

    double actuatorPosition(int actuator) {
        return actuatorLength.getAtIndex(JAVA_DOUBLE, actuator);
    }

    double actuatorVelocity(int actuator) {
        return actuatorVelocity.getAtIndex(JAVA_DOUBLE, actuator);
    }

    boolean isFreeJoint(int joint) {
        return jointType.getAtIndex(JAVA_INT, joint) == FREE_JOINT;
    }

    /** Index in qpos of a joint's first coordinate. A free joint has x, y, z, then w, x, y, z. */
    int positionIndex(int joint) {
        return jointQposAddress.getAtIndex(JAVA_INT, joint);
    }

    /**
     * Index in qvel of a joint's first velocity. A free joint has linear velocity in the world frame,
     * then angular velocity in the body's own frame.
     */
    int velocityIndex(int joint) {
        return jointDofAddress.getAtIndex(JAVA_INT, joint);
    }

    double position(int index) {
        return qpos.getAtIndex(JAVA_DOUBLE, index);
    }

    void setPosition(int index, double value) {
        qpos.setAtIndex(JAVA_DOUBLE, index, value);
    }

    double mass(int body) {
        return bodyMass.getAtIndex(JAVA_DOUBLE, body);
    }

    /**
     * Makes a body heavier or lighter, at its center of mass. Its rotational inertia stays the same.
     *
     * @param body a body that isn't part of another body
     * @param kilograms how much to add; negative to remove
     */
    void addMass(int body, double kilograms) {
        bodyMass.setAtIndex(JAVA_DOUBLE, body, mass(body) + kilograms);
        // "Subtree" masses include everything attached. Body 0 is the world, which includes everything
        for (int whole : new int[] {0, body}) {
            bodySubtreeMass.setAtIndex(JAVA_DOUBLE, whole, bodySubtreeMass.getAtIndex(JAVA_DOUBLE, whole) + kilograms);
        }
    }

    /** Changes the contype and conaffinity of a body's first geom. */
    void setCollisions(int body, int type, int affinity) {
        int geom = bodyFirstGeom.getAtIndex(JAVA_INT, body);
        geomContype.setAtIndex(JAVA_INT, geom, type);
        geomAffinity.setAtIndex(JAVA_INT, geom, affinity);
    }

    /** The torque (or force) that it takes to get an actuator's joint moving: frictionloss in the model file. */
    double jointFriction(int actuator) {
        return jointFrictions().getAtIndex(JAVA_DOUBLE, velocityIndex(joint(actuator)));
    }

    void setJointFriction(int actuator, double value) {
        jointFrictions().setAtIndex(JAVA_DOUBLE, velocityIndex(joint(actuator)), value);
    }

    /** The coefficient of friction of the first geom of the body that an actuator's joint moves, e.g. a wheel. */
    double grip(int actuator) {
        return geomFrictions().getAtIndex(JAVA_DOUBLE, 3L * firstGeom(actuator));
    }

    void setGrip(int actuator, double coefficient) {
        geomFrictions().setAtIndex(JAVA_DOUBLE, 3L * firstGeom(actuator), coefficient);
    }

    private int joint(int actuator) {
        return array(model, MODEL_ACTUATOR_TRNID, JAVA_INT, 2 * size(MODEL_NU)).getAtIndex(JAVA_INT, 2L * actuator);
    }

    private int firstGeom(int actuator) {
        int body = array(model, MODEL_JNT_BODYID, JAVA_INT, size(MODEL_NJNT)).getAtIndex(JAVA_INT, joint(actuator));
        return bodyFirstGeom.getAtIndex(JAVA_INT, body);
    }

    private MemorySegment jointFrictions() {
        return array(model, MODEL_DOF_FRICTIONLOSS, JAVA_DOUBLE, size(MODEL_NV));
    }

    /** Three numbers for each geom: sliding, turning on the spot, and rolling. */
    private MemorySegment geomFrictions() {
        return array(model, MODEL_GEOM_FRICTION, JAVA_DOUBLE, 3 * size(MODEL_NGEOM));
    }

    /** Returns a copy of every joint position. */
    double[] positions() {
        return qpos.toArray(JAVA_DOUBLE);
    }

    double velocity(int index) {
        return qvel.getAtIndex(JAVA_DOUBLE, index);
    }

    void setVelocity(int index, double value) {
        qvel.setAtIndex(JAVA_DOUBLE, index, value);
    }

    /** The mjModel itself, for calling more of MuJoCo's functions, such as the ones that draw. */
    MemorySegment modelPointer() {
        return model;
    }

    /** The mjData itself. See {@link #modelPointer}. */
    MemorySegment dataPointer() {
        return data;
    }

    @Override
    public void close() {
        call(deleteData, data);
        call(deleteModel, model);
        arena.close();
    }

    private long size(long offset) {
        return model.get(JAVA_LONG, offset);
    }

    /**
     * Follows a pointer field of a struct to the array it points at. Tying it to the arena means that
     * using it after close() throws an exception instead of reading freed memory.
     */
    private MemorySegment array(MemorySegment struct, long offset, MemoryLayout element, long count) {
        return struct.get(ADDRESS, offset).reinterpret(element.byteSize() * count, arena, null);
    }

    static MethodHandle bind(SymbolLookup symbols, String name, FunctionDescriptor descriptor) {
        return Linker.nativeLinker().downcallHandle(symbols.findOrThrow(name), descriptor);
    }

    static Object call(MethodHandle function, Object... arguments) {
        try {
            return function.invokeWithArguments(arguments);
        } catch (Throwable e) {
            throw new IllegalStateException("MuJoCo call failed", e);
        }
    }
}
