#ifndef TRON_VISION_OBSTACLE_KINDS_H
#define TRON_VISION_OBSTACLE_KINDS_H

#include <string>
#include <vector>

namespace tron_vision {

enum class ObstacleKind { kPerson, kAnimal, kObject, kIgnore };

// Class names of the model by kind; any other class of the model is an object.
struct ClassKinds {
  std::vector<std::string> person;
  std::vector<std::string> animal;
  std::vector<std::string> ignore;

  ObstacleKind KindOf(const std::string& class_name) const;
};

// Each name has to be a class of the model and person must not be empty: a person the lists do not name would count
// as an object, with the smaller zones of one. False with why.
bool CheckKinds(const ClassKinds& kinds, const std::vector<std::string>& classes, const std::string& labels_path,
                std::string& error);

}  // namespace tron_vision

#endif  // TRON_VISION_OBSTACLE_KINDS_H
