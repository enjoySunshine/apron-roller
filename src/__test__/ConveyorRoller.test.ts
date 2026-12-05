import { describe, expect, it } from "vitest";

import { World } from "../dynamics/World";
import { EdgeShape } from "../collision/shape/EdgeShape";
import { BoxShape } from "../collision/shape/BoxShape";
import type { Body } from "../dynamics/Body";
import type { Fixture } from "../dynamics/Fixture";
import { Serializer } from "../serializer";

// Register the narrow-phase contact callbacks used by the Edge/Box scene.
import "../collision/shape/CollideEdgePolygon";
import "../collision/shape/CollidePolygon";

const DT = 1 / 60;
const SETTLE_STEPS = 180;
const DRIVE_STEPS = 120;

interface RollerScene {
  world: World;
  ground: Body;
  groundFixture: Fixture;
  box: Body;
  boxFixture: Fixture;
  floating: Body | null;
  floatingFixture: Fixture | null;
}

interface CreateSceneOptions {
  rollerSpeed?: number;
  groundFriction?: number;
  groundDensity?: number;
  includeFloating?: boolean;
}

function createRollerScene(options: CreateSceneOptions = {}): RollerScene {
  const world = new World({ gravity: { x: 0, y: -10 }, allowSleep: true });

  const ground = world.createBody({ type: "static", position: { x: 0, y: 0 } });
  const groundFixture = ground.createFixture({
    shape: new EdgeShape({ x: -80, y: 0 }, { x: 80, y: 0 }),
    friction: options.groundFriction ?? 1,
    density: options.groundDensity ?? 0,
    rollerSpeed: options.rollerSpeed ?? 0,
  });

  const box = world.createBody({
    type: "dynamic",
    position: { x: 0, y: 0.5 },
    fixedRotation: true,
  });
  const boxFixture = box.createFixture({
    shape: new BoxShape(0.4, 0.4),
    density: 1,
    friction: 1,
  });

  let floating: Body | null = null;
  let floatingFixture: Fixture | null = null;
  if (options.includeFloating) {
    floating = world.createBody({
      type: "dynamic",
      position: { x: 5, y: 3 },
      fixedRotation: true,
      gravityScale: 0,
    });
    floatingFixture = floating.createFixture({
      shape: new BoxShape(0.3, 0.3),
      density: 1,
      friction: 1,
    });
  }

  return { world, ground, groundFixture, box, boxFixture, floating, floatingFixture };
}

function advance(world: World, steps: number): void {
  for (let i = 0; i < steps; i++) {
    world.step(DT);
  }
}

function positionOf(body: Body): { x: number; y: number } {
  const p = body.getPosition();
  return { x: p.x, y: p.y };
}

function velocityXOf(body: Body): number {
  return body.getLinearVelocity().x;
}

function findBodies(world: World): Body[] {
  const bodies: Body[] = [];
  for (let body = world.getBodyList(); body !== null; body = body.getNext()) {
    bodies.push(body);
  }
  return bodies;
}

describe("apron roller fixture speed", () => {
  it("settles the box on the stationary edge before the roller is started", () => {
    const scene = createRollerScene();

    advance(scene.world, SETTLE_STEPS);

    expect(scene.box.isAwake()).toBe(false);
    expect(positionOf(scene.box)).toEqual({ x: 0, y: 0.4149999999616877 });
    expect(velocityXOf(scene.box)).toBe(0);
  });

  it("accelerates a sleeping box to roller speed 4 with the expected first step and endpoint", () => {
    const scene = createRollerScene();
    advance(scene.world, SETTLE_STEPS);

    scene.groundFixture.setRollerSpeed(4);

    scene.world.step(DT);
    const first = {
      x: scene.box.getPosition().x,
      y: scene.box.getPosition().y,
      vx: velocityXOf(scene.box),
    };

    advance(scene.world, DRIVE_STEPS - 1);
    const final = {
      x: scene.box.getPosition().x,
      y: scene.box.getPosition().y,
      vx: velocityXOf(scene.box),
    };

    expect(first.x).toBeCloseTo(0.002777777777777777, 15);
    expect(first.vx).toBeCloseTo(0.1666666666666667, 15);
    expect(first.y).toBeCloseTo(0.415, 10);

    expect(final.x).toBe(7.233333333333328);
    expect(final.y).toBe(0.4149999999999999);
    expect(final.vx).toBe(4);
    expect(scene.box.isAwake()).toBe(true);
  });

  it.each([
    { speed: -2, expectedX: -3.816666666666663, expectedVx: -2 },
    { speed: 0, expectedX: 0, expectedVx: 0 },
  ])("produces the expected endpoint for roller speed $speed", ({ speed, expectedX, expectedVx }) => {
    const scene = createRollerScene();
    advance(scene.world, SETTLE_STEPS);

    scene.groundFixture.setRollerSpeed(speed);
    advance(scene.world, DRIVE_STEPS);

    expect(positionOf(scene.box).x).toBeCloseTo(expectedX, 14);
    expect(velocityXOf(scene.box)).toBe(expectedVx);
    expect(positionOf(scene.box).y).toBe(0.4149999999999999);
  });

  it("clears a previously driven contact when roller speed is returned to zero", () => {
    const scene = createRollerScene();
    advance(scene.world, SETTLE_STEPS);

    scene.groundFixture.setRollerSpeed(4);
    advance(scene.world, DRIVE_STEPS);
    expect(velocityXOf(scene.box)).toBe(4);
    expect(positionOf(scene.box).x).toBe(7.233333333333328);

    scene.groundFixture.setRollerSpeed(0);
    advance(scene.world, DRIVE_STEPS);

    expect(velocityXOf(scene.box)).toBe(0);
    expect(positionOf(scene.box).x).toBeCloseTo(8, 10);
  });

  it("does not move a box that is not touching the roller", () => {
    const scene = createRollerScene({ includeFloating: true });

    advance(scene.world, SETTLE_STEPS);
    scene.groundFixture.setRollerSpeed(4);
    advance(scene.world, DRIVE_STEPS);

    expect(scene.floating).not.toBeNull();
    expect(scene.floatingFixture).not.toBeNull();
    expect(positionOf(scene.floating as Body)).toEqual({ x: 5, y: 3 });
    expect(velocityXOf(scene.floating as Body)).toBe(0);
  });

  it("does not drive the box when the ground friction is zero", () => {
    const scene = createRollerScene({ groundFriction: 0 });
    advance(scene.world, SETTLE_STEPS);

    scene.groundFixture.setRollerSpeed(4);
    advance(scene.world, DRIVE_STEPS);

    expect(positionOf(scene.box).x).toBe(0);
    expect(velocityXOf(scene.box)).toBe(0);
  });

  it("persists roller speed and fixture friction/density through the scene serializer", () => {
    const scene = createRollerScene({ groundDensity: 1 });
    advance(scene.world, SETTLE_STEPS);
    scene.groundFixture.setRollerSpeed(4);

    const json = Serializer.toJson(scene.world);
    expect(JSON.stringify(json)).toContain('"rollerSpeed":4');

    const restoredWorld = Serializer.fromJson(json);
    const restoredBodies = findBodies(restoredWorld);
    const restoredGround = restoredBodies.find((body) => body.getType() === "static") as Body;
    const restoredBox = restoredBodies.find((body) => body.getType() === "dynamic") as Body;
    const restoredGroundFixture = restoredGround.getFixtureList() as Fixture;
    const restoredBoxFixture = restoredBox.getFixtureList() as Fixture;

    expect(restoredGroundFixture.getRollerSpeed()).toBe(4);
    expect(restoredGroundFixture.getFriction()).toBe(1);
    expect(restoredGroundFixture.getDensity()).toBe(1);
    expect(restoredBoxFixture.getFriction()).toBe(1);
    expect(restoredBoxFixture.getDensity()).toBe(1);
    expect(restoredBox.getPosition().x).toBe(0);
    expect(restoredBox.getPosition().y).toBe(0.4149999999616877);

    advance(restoredWorld, DRIVE_STEPS);

    expect(restoredGroundFixture.getRollerSpeed()).toBe(4);
    expect(restoredBox.getPosition().x).toBe(7.233333333333328);
    expect(restoredBox.getPosition().y).toBe(0.4149999999999999);
    expect(restoredBox.getLinearVelocity().x).toBe(4);
  });

  it("supports the conveyor/belt/tangent-speed aliases and direct property assignment", () => {
    const scene = createRollerScene();

    scene.groundFixture.rollerSpeed = 2;
    expect(scene.groundFixture.getRollerSpeed()).toBe(2);
    expect(scene.groundFixture.getConveyorSpeed()).toBe(2);
    expect(scene.groundFixture.getBeltSpeed()).toBe(2);
    expect(scene.groundFixture.getTangentSpeed()).toBe(2);

    scene.groundFixture.setConveyorSpeed(-1);
    expect(scene.groundFixture.rollerSpeed).toBe(-1);

    scene.groundFixture.setBeltSpeed(0.5);
    expect(scene.groundFixture.getTangentSpeed()).toBe(0.5);

    scene.groundFixture.setTangentSpeed(0);
    expect(scene.groundFixture.getRollerSpeed()).toBe(0);

    scene.groundFixture.setSpeed(3);
    expect(scene.groundFixture.getSpeed()).toBe(3);
    expect(scene.groundFixture.rollerSpeed).toBe(3);
  });
});
