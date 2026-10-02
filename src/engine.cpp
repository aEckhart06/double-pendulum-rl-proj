#include "../include/engine.h"
#include <vector>


// VECTOR CLASS
Vect2::Vect2(float x, float y) {
    this->x = x;
    this->y = y;
};

Vect2 Vect2::add(Vect2 other){
    return Vect2(x + other.x, y + other.y);
};
Vect2 Vect2::sub(Vect2 other){
    return Vect2(x - other.x, y - other.y);
};
Vect2 Vect2::scale(float scalar){
    return Vect2(x * scalar, y * scalar);
};
float Vect2::dot(Vect2 other){
    return x * other.x + y * other.y;
};
Vect2 Vect2::crossSv(float scalar){
    return Vect2(-y * scalar, x * scalar);
};
float Vect2::cross2d(Vect2 other){
    return x*other.y - y*other.x;
} 


// RIGID BODY CLASS
Body::Body(float m, Vect2 x, Vect2 v, Vect2 a, float w, float I)
    : mass(m), pos(x), vel(v), acc(a), omega(w), I(I) {}

void Body::update_state(float dt){
    vel.x += acc.x * dt;
    vel.y += acc.y * dt;
    pos.x += vel.x * dt;
    pos.y += vel.y * dt;
    theta = theta + omega * dt;
}
void Body::apply_impulse(Vect2 impulse, Vect2 worldPoint) {
    Vect2 r = worldPoint.sub(pos);
    float angImpulse = r.cross2d(impulse);

    vel = vel.add(impulse.scale(1/mass));
    omega += angImpulse / I;
}
void Body::compute_net_force(std::vector<Vect2> forces){
    Vect2 net_force = Vect2(0,0);
    for (Vect2 force : forces) {
        net_force = net_force.add(force);
    }
    acc.x = net_force.x / mass;
    acc.y = net_force.y / mass;
}
void Body::compute_net_torque(std::vector<Vect2> torques){}

// WORLD CLASS
World::World(float g, std::vector<Body> bodies) : gravity(g), bodies(bodies) {}
void World::update_state(float dt){
    for (Body& b : bodies) {
        // Compute all Forces
        Vect2 grav = Vect2(0, gravity).scale(b.mass);


        // ######################
        // Can we simplify all of this by only computing the impulses?
        // ######################
        b.compute_net_force({grav});
        b.compute_net_torque({});
        b.update_state(dt);
    }
}
void World::detectCollisions(){
    
}

// COLLISION HELPER CLASS
std::vector<> CollisionHelper::handleCollisions(objects, contactConstraintsForReuse = []) {

} 