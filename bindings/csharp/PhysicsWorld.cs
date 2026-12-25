using System.Runtime.InteropServices;
namespace TinyPhysics;
[StructLayout(LayoutKind.Sequential)] public struct Vec2{public float X,Y;}
[StructLayout(LayoutKind.Sequential)] public struct BodyState{public uint Id;public Vec2 Position,Velocity;public int IsStatic;public float Angle,AngularVelocity;public int IsSleeping;public uint CollisionGroup,CollisionMask;}
[StructLayout(LayoutKind.Sequential)] public struct ContactState{public uint BodyA,BodyB;public Vec2 Normal,Point;public float Depth;}
public sealed class PhysicsWorld:IDisposable{
 const string Native="tinyphysics";IntPtr handle;
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern IntPtr tp_world_create(float gx,float gy);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_destroy(IntPtr w);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_set_gravity(IntPtr w,float gx,float gy);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern uint tp_world_create_circle(IntPtr w,float x,float y,float r,float m,int s);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern uint tp_world_create_box(IntPtr w,float x,float y,float hx,float hy,float m,int s);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_apply_torque(IntPtr w,uint id,float torque);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_set_angle(IntPtr w,uint id,float angle);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_advance(IntPtr w,float frameTime);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_set_fixed_timestep(IntPtr w,float dt);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_wake(IntPtr w,uint id);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_sleep(IntPtr w,uint id);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_set_collision_filter(IntPtr w,uint id,uint group,uint mask);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern void tp_world_step(IntPtr w,float dt);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern uint tp_world_body_count(IntPtr w);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern int tp_world_get_body(IntPtr w,uint i,out BodyState state);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern uint tp_world_contact_count(IntPtr w);
 [DllImport(Native,CallingConvention=CallingConvention.Cdecl)]static extern int tp_world_get_contact(IntPtr w,uint i,out ContactState state);
 public PhysicsWorld(float gravityX=0,float gravityY=-9.81f){handle=tp_world_create(gravityX,gravityY);if(handle==IntPtr.Zero)throw new InvalidOperationException("Native TinyPhysics library could not be loaded or initialized.");}
 IntPtr Handle=>handle!=IntPtr.Zero?handle:throw new ObjectDisposedException(nameof(PhysicsWorld));
 public void SetGravity(float x,float y)=>tp_world_set_gravity(Handle,x,y);
 public uint CreateCircle(float x,float y,float radius,float mass=1,bool isStatic=false)=>tp_world_create_circle(Handle,x,y,radius,mass,isStatic?1:0);
 public uint CreateBox(float x,float y,float halfWidth,float halfHeight,float mass=1,bool isStatic=false)=>tp_world_create_box(Handle,x,y,halfWidth,halfHeight,mass,isStatic?1:0);
 public void ApplyTorque(uint id,float torque)=>tp_world_apply_torque(Handle,id,torque);
 public void SetAngle(uint id,float angle)=>tp_world_set_angle(Handle,id,angle);
 public void Advance(float frameTime)=>tp_world_advance(Handle,frameTime);
 public void SetFixedTimestep(float dt)=>tp_world_set_fixed_timestep(Handle,dt);
 public void Wake(uint id)=>tp_world_wake(Handle,id);
 public void Sleep(uint id)=>tp_world_sleep(Handle,id);
 public void SetCollisionFilter(uint id,uint group,uint mask)=>tp_world_set_collision_filter(Handle,id,group,mask);
 public void Step(float dt)=>tp_world_step(Handle,dt);
 public uint BodyCount=>tp_world_body_count(Handle);
 public BodyState GetBody(uint index){if(tp_world_get_body(Handle,index,out var s)==0)throw new ArgumentOutOfRangeException(nameof(index));return s;}
 public uint ContactCount=>tp_world_contact_count(Handle);
 public ContactState GetContact(uint index){if(tp_world_get_contact(Handle,index,out var s)==0)throw new ArgumentOutOfRangeException(nameof(index));return s;}
 public void Dispose(){if(handle!=IntPtr.Zero){tp_world_destroy(handle);handle=IntPtr.Zero;}GC.SuppressFinalize(this);}
 ~PhysicsWorld(){if(handle!=IntPtr.Zero)tp_world_destroy(handle);}
}
