#include "tinyphysics/physics.hpp"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <algorithm>
#include <chrono>
#include <cmath>
static void circle(ImDrawList*d,ImVec2 p,float r,ImU32 c){d->AddCircleFilled(p,r,c,32);d->AddCircle(p,r,IM_COL32(20,24,32,255),32,1.5f);}
static void box(ImDrawList*d,ImVec2 c,ImVec2 h,float angle,ImU32 fill,ImU32 outline){
 const float ca=std::cos(angle),sa=std::sin(angle);
 ImVec2 corners[4]={
  {c.x+(-h.x*ca-(-h.y)*sa),c.y+(-h.x*sa+(-h.y)*ca)},
  {c.x+( h.x*ca-(-h.y)*sa),c.y+( h.x*sa+(-h.y)*ca)},
  {c.x+( h.x*ca-h.y*sa),c.y+( h.x*sa+h.y*ca)},
  {c.x+(-h.x*ca-h.y*sa),c.y+(-h.x*sa+h.y*ca)}
 };
 d->AddQuadFilled(corners[0],corners[1],corners[2],corners[3],fill);
 d->AddQuad(corners[0],corners[1],corners[2],corners[3],outline,1.5f);
}
int main(){
 if(!glfwInit())return 1;glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
 auto*win=glfwCreateWindow(1280,800,"TinyPhysics | sandbox",nullptr,nullptr);if(!win){glfwTerminate();return 1;}glfwMakeContextCurrent(win);glfwSwapInterval(1);
 IMGUI_CHECKVERSION();ImGui::CreateContext();ImGui::StyleColorsDark();ImGui_ImplGlfw_InitForOpenGL(win,true);ImGui_ImplOpenGL3_Init("#version 330");
 tp::World world({{0,-9.81f},8});auto reset=[&]{world.clear();world.createBox({0,-4.4f},{10,.45f},1,true);world.createBox({-5.4f,0},{.4f,4.5f},1,true);world.createBox({5.4f,0},{.4f,4.5f},1,true);for(int i=0;i<5;++i)world.createCircle({-1.8f+i*.9f,.3f+i*1.05f},.38f);};reset();
 bool paused=false,stats=true,boundaries=true,normals=true;float gravity=-9.81f,scale=1,acc=0;std::uint32_t selectedId=0;int solverIterations=8;char scenePath[256]="tinyphysics_scene.json";constexpr float dt=1.f/120.f;
 auto frameStart=std::chrono::steady_clock::now();
 while(!glfwWindowShouldClose(win)){glfwPollEvents();ImGui_ImplOpenGL3_NewFrame();ImGui_ImplGlfw_NewFrame();ImGui::NewFrame();
  ImGui::Begin("TinyPhysics controls");ImGui::Text("2D rigid-body sandbox | C++20");
  if(ImGui::Button(paused?"Resume":"Pause"))paused=!paused;ImGui::SameLine();if(ImGui::Button("Single step")){if(paused)world.step(dt);}ImGui::SameLine();if(ImGui::Button("Reset"))reset();
  ImGui::SliderFloat("Gravity Y",&gravity,-30,0);ImGui::SliderFloat("Time scale",&scale,.1f,2);world.setGravity({0,gravity});
  if(ImGui::SliderInt("Solver iterations",&solverIterations,1,32))world.setSolverIterations(solverIterations);
  if(ImGui::Button("Spawn circle"))world.createCircle({0,3},.35f);ImGui::SameLine();if(ImGui::Button("Spawn box"))world.createBox({0,3},{.35f,.35f});
  if(ImGui::Button("Stress: 100 circles"))for(int i=0;i<100;++i)world.createCircle({-4.f+(i%10)*.8f,3.f+(i/10)*.75f},.22f);
  if(selectedId!=0&&ImGui::Button("Delete selected")){world.destroyBody(selectedId);selectedId=0;}
  ImGui::InputText("Scene path",scenePath,sizeof(scenePath));
  if(ImGui::Button("Save scene"))world.saveScene(scenePath);ImGui::SameLine();if(ImGui::Button("Load scene"))world.loadScene(scenePath);
  ImGui::Checkbox("Body boundaries",&boundaries);ImGui::SameLine();ImGui::Checkbox("Contact normals",&normals);
  ImGui::Checkbox("Statistics",&stats);if(stats){
   auto frameEnd=std::chrono::steady_clock::now();
   float frameTime=std::chrono::duration<float,std::milli>(frameEnd-frameStart).count();
   ImGui::Separator();ImGui::Text("Bodies: %zu",world.bodyCount());ImGui::Text("Contacts: %zu",world.contacts().size());
   ImGui::Text("Broad-phase candidates: %zu",world.broadPhaseCandidateCount());ImGui::Text("Broad-phase cells: %zu",world.broadPhaseCellCount());
   ImGui::Text("Frame time: %.3f ms",frameTime);ImGui::Text("FPS: %.1f",frameTime>0?1000.f/frameTime:0);
   ImGui::Text("Fixed timestep: %.5f s",dt);ImGui::Text("Solver iterations: %d",world.solverIterations());
  }ImGui::End();
  if(!paused)acc+=std::min(ImGui::GetIO().DeltaTime,.05f)*scale;while(acc>=dt){world.step(dt);acc-=dt;}
  ImGui::Begin("Simulation");ImGui::Text("Live world view");ImVec2 p=ImGui::GetCursorScreenPos(),sz=ImGui::GetContentRegionAvail();sz.x=std::max(sz.x,100.f);sz.y=std::max(sz.y,100.f);
  auto*d=ImGui::GetWindowDrawList();d->AddRectFilled(p,{p.x+sz.x,p.y+sz.y},IM_COL32(15,19,27,255));
  auto screen=[&](tp::Vec2 v){return ImVec2(p.x+sz.x*.5f+v.x*45,p.y+sz.y*.78f-v.y*45);};
  for(const auto&b:world.bodies()){auto c=screen(b.position);ImU32 col=b.isStatic?IM_COL32(95,110,130,255):IM_COL32(80,170,235,255);if(b.shape==tp::Shape::Circle)circle(d,c,b.radius*45,col);else box(d,c,{b.halfSize.x*45,b.halfSize.y*45},b.angle,col,IM_COL32(20,24,32,255));}
  if(boundaries)for(const auto&b:world.bodies()){auto c=screen(b.position);ImU32 outline=b.id==selectedId?IM_COL32(255,220,80,255):IM_COL32(190,210,220,180);if(b.shape==tp::Shape::Circle)d->AddCircle(c,b.radius*45,outline,32,1);else box(d,c,{b.halfSize.x*45,b.halfSize.y*45},b.angle,IM_COL32(0,0,0,0),outline);}
  if(normals)for(const auto&contact:world.contacts()){auto point=screen(contact.point),end=screen(contact.point+contact.normal*(.35f));d->AddLine(point,end,IM_COL32(255,90,90,255),2);}
  ImVec2 mouse=ImGui::GetIO().MousePos;
  if(ImGui::IsMouseClicked(0)&&mouse.x>=p.x&&mouse.x<=p.x+sz.x&&mouse.y>=p.y&&mouse.y<=p.y+sz.y){
   selectedId=0;
   for(const auto&b:world.bodies()){auto c=screen(b.position);float dx=mouse.x-c.x,dy=mouse.y-c.y;if(b.shape==tp::Shape::Circle){if(dx*dx+dy*dy<=b.radius*b.radius*45*45){selectedId=b.id;break;}}else{float ca=std::cos(-b.angle),sa=std::sin(-b.angle);float lx=dx*ca-dy*sa,ly=dx*sa+dy*ca;if(std::abs(lx)<=b.halfSize.x*45&&std::abs(ly)<=b.halfSize.y*45){selectedId=b.id;break;}}}
  }
  ImGui::Dummy(sz);ImGui::End();
  ImGui::Begin("Inspector");
  if(selectedId==0){ImGui::Text("No body selected");}
  else if(auto*b=world.getBody(selectedId)){
   ImGui::Text("ID: %u",b->id);ImGui::Text("Shape: %s",b->shape==tp::Shape::Circle?"Circle":"Box");
   ImGui::Text("Position: %.3f, %.3f",b->position.x,b->position.y);ImGui::Text("Velocity: %.3f, %.3f",b->velocity.x,b->velocity.y);
   ImGui::Text("Angle: %.3f rad",b->angle);ImGui::Text("Angular velocity: %.3f",b->angularVelocity);
   ImGui::Text("Mass: %.3f",b->mass);ImGui::Text("Sleeping: %s",b->isSleeping?"yes":"no");ImGui::Text("Static: %s",b->isStatic?"yes":"no");
   float position[2]={b->position.x,b->position.y};
   if(ImGui::DragFloat2("Position",position,-.1f,-100.f,100.f))b->position={position[0],position[1]};
   float velocity[2]={b->velocity.x,b->velocity.y};
   if(ImGui::DragFloat2("Velocity",velocity,-.1f,-100.f,100.f))b->velocity={velocity[0],velocity[1]};
   float mass=b->mass,restitution=b->restitution,friction=b->friction,angle=b->angle;
   if(ImGui::DragFloat("Mass",&mass,.01f,.001f,1000.f))world.setMass(b->id,mass,b->isStatic);
   if(ImGui::SliderFloat("Restitution",&restitution,0,1))world.setMaterial(b->id,restitution,b->friction);
   if(ImGui::SliderFloat("Friction",&friction,0,2))world.setMaterial(b->id,b->restitution,friction);
   if(ImGui::SliderAngle("Angle",&angle,-180,180))world.setAngle(b->id,angle);
   bool isStatic=b->isStatic;
   if(ImGui::Checkbox("Static",&isStatic))world.setMass(b->id,b->mass,isStatic);
  }else{selectedId=0;}
  ImGui::End();
  ImGui::Render();int w,h;glfwGetFramebufferSize(win,&w,&h);glViewport(0,0,w,h);glClearColor(.06f,.07f,.09f,1);glClear(GL_COLOR_BUFFER_BIT);ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());glfwSwapBuffers(win);
  frameStart=std::chrono::steady_clock::now();
 }
 ImGui_ImplOpenGL3_Shutdown();ImGui_ImplGlfw_Shutdown();ImGui::DestroyContext();glfwDestroyWindow(win);glfwTerminate();return 0;
}
