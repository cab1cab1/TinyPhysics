using TinyPhysics;

using var world = new PhysicsWorld(0, -10);
world.SetFixedTimestep(1.0f / 120.0f);
uint floor = world.CreateBox(0, -1, 3, 0.5f, 1, true);
uint ball = world.CreateCircle(0, 0, 0.5f, 1);
world.SetCollisionFilter(ball, 1, 1);
world.SetMaterial(ball, 0.2f, 0.6f);
world.ApplyImpulse(ball, 2, 0);
world.Advance(0.25f);

if (world.BodyCount != 2) throw new InvalidOperationException("body count mismatch");
var state = world.GetBody(1);
if (!float.IsFinite(state.Position.X) || !float.IsFinite(state.Position.Y))
    throw new InvalidOperationException("body state is not finite");

world.Sleep(ball);
world.Wake(ball);
world.SetSolverIterations(8);
world.Step(1.0f / 60.0f);

string scene = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "tinyphysics-csharp-smoke.json");
if (!world.SaveScene(scene)) throw new InvalidOperationException("scene save failed");
using var loaded = new PhysicsWorld();
if (!loaded.LoadScene(scene)) throw new InvalidOperationException("scene load failed");
if (loaded.BodyCount != 2) throw new InvalidOperationException("scene body count mismatch");
if (loaded.GetBody(0).Radius <= 0) throw new InvalidOperationException("scene body state mismatch");

world.DestroyBody(ball);
if (world.BodyCount != 1) throw new InvalidOperationException("body destruction failed");

Console.WriteLine("TinyPhysics C# integration smoke test passed.");
