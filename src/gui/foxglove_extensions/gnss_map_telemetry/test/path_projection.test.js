const assert = require("node:assert/strict");
const test = require("node:test");
const {pathToGeographicPoints, transformBetween} = require("../src/extension.js");

const identity = {x: 0, y: 0, z: 0, w: 1};

test("projects an odom path around the current GNSS vessel position", () => {
  const transforms = new Map([[
    "base_link",
    {parent: "odom", rotation: identity, translation: {x: 100, y: 200, z: 0}},
  ]]);
  const path = {
    header: {frame_id: "odom"},
    poses: [
      {pose: {position: {x: 100, y: 200, z: 0}}},
      {pose: {position: {x: 110, y: 220, z: 0}}},
    ],
  };
  const points = pathToGeographicPoints(path, transforms, 35, 139);
  assert.equal(points.length, 2);
  assert.ok(Math.abs(points[0][0] - 35) < 1e-10);
  assert.ok(Math.abs(points[0][1] - 139) < 1e-10);
  assert.ok(points[1][0] > 35);
  assert.ok(points[1][1] > 139);
});

test("converts a map-frame route through map to odom TF", () => {
  const transforms = new Map([
    ["odom", {parent: "map", rotation: identity, translation: {x: 10, y: 20, z: 0}}],
    ["base_link", {parent: "odom", rotation: identity, translation: {x: 100, y: 200, z: 0}}],
  ]);
  const mapToOdom = transformBetween(transforms, "map", "odom");
  assert.deepEqual(mapToOdom.translation, {x: -10, y: -20, z: 0});
  const points = pathToGeographicPoints({
    header: {frame_id: "map"},
    poses: [{pose: {position: {x: 115, y: 225, z: 0}}}],
  }, transforms, 35, 139);
  assert.equal(points.length, 1);
  assert.ok(points[0][0] > 35);
  assert.ok(points[0][1] > 139);
});

test("omits paths until TF and GNSS are both available", () => {
  assert.deepEqual(pathToGeographicPoints({header: {frame_id: "odom"}, poses: []}, new Map(), 35, 139), []);
});
