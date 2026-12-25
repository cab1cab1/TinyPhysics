#include "tinyphysics/physics.hpp"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <algorithm>
static void circle(ImDrawList*d,ImVec2 p,float r,ImU32 c){d->AddCircleFilled(p,r,c,32);d->AddCircle(p,r,IM_COL32(20,24,32,255),32,1.5f);}
int main(){
 if(!glfwInit())return 1;glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
 auto*win=glfwCreateWindow(1280,800,"TinyPhysics | sandbox",nullptr,nullptr);if(!win){glfwTerminate();return 1;}glfwMakeContextCurrent(win);glfwSwapInterval(1);
 IMGUI_CHECKVERSION();ImGui::CreateContext();ImGui::StyleColorsDark();ImGui_ImplGlfw_InitForOpenGL(win,true);ImGui_ImplOpenGL3_Init("#version 330");
 tp::World world({{0,-9.81f},8});auto reset=[&]{world.clear();world.createBox({0,-4.4f},{10,.45f},1,true);world.createBox({-5.4f,0},{.4f,4.5f},1,true);world.createBox({5.4f,0},{.4f,4.5f},1,true);for(int i=0;i<5;++i)world.createCircle({-1.8f+i*.9f,.3f+i*1.05f},.38f);};reset();
 bool paused=false,stats=true;float gravity=-9.81f,scale=1,acc=0;constexpr float dt=1.f/120.f;
 while(!glfwWindowShouldClose(win)){glfwPollEvents();ImGui_ImplOpenGL3_NewFrame();ImGui_ImplGlfw_NewFrame();ImGui::NewFrame();
  ImGui::Begin("TinyPhysics controls");ImGui::Text("2D rigid-body sandbox | C++20");
  if(ImGui::Button(paused?"Resume":"Pause"))paused=!paused;ImGui::SameLine();if(ImGui::Button("Single step")){if(paused)world.step(dt);}ImGui::SameLine();if(ImGui::Button("Reset"))reset();
  ImGui::SliderFloat("Gravity Y",&gravity,-30,0);ImGui::SliderFloat("Time scale",&scale,.1f,2);world.setGravity({0,gravity});
  if(ImGui::Button("Spawn circle"))world.createCircle({0,3},.35f);ImGui::SameLine();if(ImGui::Button("Spawn box"))world.createBox({0,3},{.35f,.35f});
  ImGui::Checkbox("Statistics",&stats);if(stats){ImGui::Separator();ImGui::Text("Bodies: %zu",world.bodyCount());ImGui::Text("Fixed timestep: %.5f s",dt);ImGui::Text("Solver iterations: 8");}ImGui::End();
  if(!paused)acc+=std::min(ImGui::GetIO().DeltaTime,.05f)*scale;while(acc>=dt){world.step(dt);acc-=dt;}
  ImGui::Begin("Simulation");ImGui::Text("Live world view");ImVec2 p=ImGui::GetCursorScreenPos(),sz=ImGui::GetContentRegionAvail();sz.x=std::max(sz.x,100.f);sz.y=std::max(sz.y,100.f);
  auto*d=ImGui::GetWindowDrawList();d->AddRectFilled(p,{p.x+sz.x,p.y+sz.y},IM_COL32(15,19,27,255));
  auto screen=[&](tp::Vec2 v){return ImVec2(p.x+sz.x*.5f+v.x*45,p.y+sz.y*.78f-v.y*45);};
  for(const auto&b:world.bodies()){auto c=screen(b.position);ImU32 col=b.isStatic?IM_COL32(95,110,130,255):IM_COL32(80,170,235,255);if(b.shape==tp::Shape::Circle)circle(d,c,b.radius*45,col);else{ImVec2 h{b.halfSize.x*45,b.halfSize.y*45};d->AddRectFilled({c.x-h.x,c.y-h.y},{c.x+h.x,c.y+h.y},col,3);d->AddRect({c.x-h.x,c.y-h.y},{c.x+h.x,c.y+h.y},IM_COL32(20,24,32,255),3);}}
  ImGui::Dummy(sz);ImGui::End();ImGui::Render();int w,h;glfwGetFramebufferSize(win,&w,&h);glViewport(0,0,w,h);glClearColor(.06f,.07f,.09f,1);glClear(GL_COLOR_BUFFER_BIT);ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());glfwSwapBuffers(win);
 }
 ImGui_ImplOpenGL3_Shutdown();ImGui_ImplGlfw_Shutdown();ImGui::DestroyContext();glfwDestroyWindow(win);glfwTerminate();return 0;
}
