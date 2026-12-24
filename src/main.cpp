#include <javelin.hpp>
#include <math.h>

int main(int argc, char *argv[])
{
	Eigen::Matrix3d inertia{
		{1, 0, 0},
		{0, 1, 0},
		{0, 0, 1},
	};

	javelin::World *world = new javelin::World();
	javelin::Model *model = javelin::Model::create(1.0, inertia, "body");

	model->addSensor(new javelin::ImuSensor());
	world->insertModel(model, "/tmp/actuator0");

	world->spin();

	delete world;
	delete model;

	return 0;
}
