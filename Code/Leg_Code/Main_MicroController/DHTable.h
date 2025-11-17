

#include <math.h>
#include <Matrix.h>

class DHTable {
private:
  //DH parameters for one link
  struct DHLink {
    float* theta;
    float d;
    float alpha;
    float r;
  };

  //Leg links
  DHLink l0;
  DHLink l1;
  DHLink l2;
  DHLink l3;

  //Calculates the DH Transformation Matrix given DH parameters
  static Matrix DHTransform(float theta, float d, float alpha, float r) {
    Matrix T(4, 4);
    T(0, 0) = cos(theta);
    T(0, 1) = -sin(theta) * cos(alpha);
    T(0, 2) = sin(theta) * sin(alpha);
    T(0, 3) = r * cos(theta);

    T(1, 0) = sin(theta);
    T(1, 1) = cos(theta) * cos(alpha);
    T(1, 2) = -cos(theta) * sin(alpha);
    T(1, 3) = r * sin(theta);

    T(2, 0) = 0;
    T(2, 1) = sin(alpha);
    T(2, 2) = cos(alpha);
    T(2, 3) = d;

    T(3, 0) = 0;
    T(3, 1) = 0;
    T(3, 2) = 0;
    T(3, 3) = 1;
    return T;
  }

public:
  // Constructor
  DHTable(const float* L, Matrix &tAngles) {
    //Origin -> Joint 1
    l0.theta = nullptr;
    l0.d = 0;
    l0.alpha = 0;
    l0.r = 0;
    
    //Joint 1 -> Joint 2.
    l1.theta = tAngles.copyRow(0);
    l1.d = L[0];
    l1.alpha = PI / 2;
    l1.r = 0;
    
    //Joint 2 -> Joint 3.
    l2.theta = tAngles.copyRow(1);
    l2.d = 0;
    l2.alpha = 0;
    l2.r = L[1];
    
    //Joint 3 -> Foot.
    l3.theta = tAngles.copyRow(2);
    l3.d = 0;
    l3.alpha = 0;
    l3.r = L[2];
  }

  //Calculates the overall homogeneous transformation matrix from the origin to the foot
  Matrix calcHT(int i) const {
    //Retrieve theta values from each link. If a theta pointer is null, default to 0
    float thetaJ0 = (l0.theta != nullptr) ? l0.theta[i] : 0;
    float thetaJ1 = (l1.theta != nullptr) ? l1.theta[i] : 0;
    float thetaJ2 = (l2.theta != nullptr) ? l2.theta[i] : 0;
    float thetaJ3 = (l3.theta != nullptr) ? l3.theta[i] : 0;
    
    //Calculate the homogeneous transformation for each link
    Matrix T0_1 = DHTransform(thetaJ0, l0.d, l0.alpha, l0.r);
    Matrix T1_2 = DHTransform(thetaJ1, l1.d, l1.alpha, l1.r);
    Matrix T2_3 = DHTransform(thetaJ2, l2.d, l2.alpha, l2.r);
    Matrix T3_4 = DHTransform(thetaJ3, l3.d, l3.alpha, l3.r);
    
    //Calculate overall Matrix
    Matrix T0_4 = T0_1 * T1_2 * T2_3 * T3_4;
    return T0_4;
  }

  // Destructor
  ~DHTable() {
    if (l1.theta) delete[] l1.theta;
    if (l2.theta) delete[] l2.theta;
    if (l3.theta) delete[] l3.theta;
  }
};

#endif
