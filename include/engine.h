#include <vector>

class Vect2 {
    public:
        float x;
        float y;
        Vect2(float x, float y);
        Vect2 add(Vect2 other);
        Vect2 sub(Vect2 other);
        Vect2 scale(float scalar);
        float dot(Vect2 other);
        Vect2 crossSv(float scalar);
        float cross2d(Vect2 other);
};

class Body {
    public:
    float mass;
    Vect2 pos;
    Vect2 vel;
    Vect2 acc;
    float theta = 0;
    float omega;
    float I;
    
    Body(float m, Vect2 x, Vect2 v, Vect2 a, float w, float I);
    void update_state(float dt);
    void apply_impulse(Vect2 impulse, Vect2 worldPoint);
    void compute_net_force(std::vector<Vect2> forces);
    void compute_net_torque(std::vector<Vect2> torques);
};

class World {
    public:
    std::vector<Body> bodies;
    float gravity;
    World(float gravity, std::vector<Body> bodies);
    void update_state(float dt);

    void detectCollisions();
};

class CollisionHelper {
    static std::vector<> handleCollisions(objects, contactConstraintsForReuse = []); // Returns contacts object
    static void checkCollision(objA, objB, contactConstraintsForReuse = []);
}