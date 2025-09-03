
#include <LobotServoController.h>
#include <PS4USB.h>

// Satisfy the IDE, which needs to see the include statment in the ino too.
#ifdef dobogusinclude
#include <spi4teensy3.h>
#endif
#include <SPI.h>

USB Usb;
PS4USB PS4(&Usb);

bool printAngle, printTouch;
uint8_t oldL2Value, oldR2Value;
struct Leg {
  int thID;//Thigh ID #
  double THOFF;//Thigh
  int tID;//Femur ID #
  double TOFF;//Femur
  int lID;//Tibia ID #
  double LOFF;//Tibia
  double x;
  double y;
  double z;
};

struct Main {
  Leg *ON;
  Leg *TW;
  Leg *THR;
  Leg *FOU;
  double roll;
  double pitch;
  double yaw;
  double x;
  double y;
  double z;
};

struct AngleResults {
  int Gamma; 
  int Alpha;
  int Beta;
};

#define ID1   1
#define ID2   2
#define ID3   3
#define ID4   4
#define ID5   5
#define ID6   6
#define ID7   7
#define ID8   8
#define ID9   9
#define ID10  10
#define ID11  11
#define ID12  12
#define MAX 720
#define MIN 0

#define rxPin 19
#define txPin 18


LobotServoController myse(Serial1);


Leg ON = {ID1, 16, ID2, 25, ID3, 39, 0, 7, 11};
Leg TW = {ID4, 0, ID5, 5, ID6, 3, 0, 7, 11};
Leg THR = {ID7, 30, ID8, 0, ID9, 21, 0, 7, 11};
Leg FOU = {ID10, 11, ID11, 16, ID12, 9, 0, 7, 11};

Main Body = {&ON, &TW, &THR, &FOU, 0, 0, 0, 0, 0, 0};

void startup() {
  myse.moveServo(ON.thID, 500, 400);
  myse.moveServo(TW.thID, 500, 400);
  myse.moveServo(THR.thID, 500, 400);
  myse.moveServo(FOU.thID, 500, 400);
  delay(1000);
  myse.moveServo(ON.tID,  250, 400);
  myse.moveServo(TW.tID,  250, 400);
  myse.moveServo(THR.tID,  250, 400);
  myse.moveServo(FOU.tID, 250, 400);
  delay(1000);
  myse.moveServo(ON.lID, 250, 400);
  myse.moveServo(TW.lID, 250, 400);
  myse.moveServo(THR.lID, 250, 400);
  myse.moveServo(FOU.lID, 250, 400);
}

void sleep() {
  myse.moveServo(ON.thID, 500, 400);
  myse.moveServo(TW.thID, 500, 400);
  myse.moveServo(THR.thID, 500, 400);
  myse.moveServo(FOU.thID, 500, 400);
  delay(500);
  myse.moveServo(ON.lID, MAX, 100);
  myse.moveServo(TW.lID, MAX, 100);
  myse.moveServo(THR.lID, MAX, 100);
  myse.moveServo(FOU.lID, MAX, 100);
  delay(500);
  myse.moveServo(ON.tID, 100, 100);
  myse.moveServo(TW.tID, 100, 100);
  myse.moveServo(THR.tID, 100, 100);
  myse.moveServo(FOU.tID, 100, 100);
}
//ZOFFSET = 4cm
const float Pi = 3.141592653589793;
const double MaxLengthXY = 22.84;//Change to 22 later
const double MinLengthXY = 4.6;
const double MaxLengthZ = 18.24;//Change to 22 later
const double MinLengthZ = 6;
const double increment = 0.5;
const float Con = 180 / Pi;

void LegIK(struct Leg *leg, double x, double y, double z, struct AngleResults *results) {
  if (leg->x == x && leg->y == y && leg->z == z)
  {
    delay(10);
    return;
  }
  leg->x = x;
  leg->y = y;
  leg->z = z;
  double Femur = 6.15;
  double Thigh = 4.6;
  double Tibia = 12.09;

  double Gamma = 0;
  double Alpha = 0;
  double Beta = 0;
  //Special Cases
  double RON = sqrt(sq(x) + sq(y)) - Thigh; //1
  Gamma = atan2(y, x) * Con; //2
  //Case 1 X = 0 Z = +-max
  if ( (RON + 4.6) == MinLengthXY && z >= MaxLengthZ)
  {
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    Alpha = 180;
    Beta = 90;
    Gamma = Gamma - (leg->THOFF * 0.24);
    Alpha = Alpha - (leg->TOFF * 0.24);
    Beta = Beta - (leg->LOFF * 0.24);
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Alpha  / 0.24) > MAX)
    {
      Alpha = MAX * 0.24;
    }
    if ((Beta  / 0.24) > MAX)
    {
      Beta = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    if ((Alpha  / 0.24) < 0)
    {
      Alpha = 0;
    }
    if ((Beta  / 0.24) < 0)
    {
      Beta = 0;
    }
    results->Gamma = Gamma;
    results->Beta = Beta;
    results->Alpha = Alpha;
    delay(10);
    return;
  }
  //Case 2 Y = 0 Z = +-max
  if ( (RON + 4.6) == MinLengthXY && z >= MaxLengthZ * -1)
  {
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    Alpha = 0;
    Beta = 90;
    Gamma = Gamma - (leg->THOFF * 0.24);
    Alpha = Alpha - (leg->TOFF * 0.24);
    Beta = Beta - (leg->LOFF * 0.24);
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
      Gamma = Gamma - (leg->THOFF * 0.24);
    }
    if ((Alpha  / 0.24) > MAX)
    {
      Alpha = MAX * 0.24;
      Alpha = Alpha - (leg->TOFF * 0.24);
    }
    if ((Beta  / 0.24) > MAX)
    {
      Beta = MAX * 0.24;
      Beta = Beta - (leg->LOFF * 0.24);
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    if ((Alpha  / 0.24) < 0)
    {
      Alpha = 0;
    }
    if ((Beta  / 0.24) < 0)
    {
      Beta = 0;
    }
    results->Gamma = Gamma;
    results->Beta = Beta;
    results->Alpha = Alpha;
    delay(10);
    return;
  }
  //Case 3 X = +-max Z = 0
  if ( (RON + 4.6) >= MaxLengthXY && z == 0 || (RON + 4.6) <= MaxLengthXY * -1 && z == 0)
  {
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    Alpha = 90;
    Beta = 90;
    Gamma = Gamma - (leg->THOFF * 0.24);
    Alpha = Alpha - (leg->TOFF * 0.24);
    Beta = Beta - (leg->LOFF * 0.24);
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
      Gamma = Gamma - (leg->THOFF * 0.24);
    }
    if ((Alpha  / 0.24) > MAX)
    {
      Alpha = MAX * 0.24;
      Alpha = Alpha - (leg->TOFF * 0.24);
    }
    if ((Beta  / 0.24) > MAX)
    {
      Beta = MAX * 0.24;
      Beta = Beta - (leg->LOFF * 0.24);
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    if ((Alpha  / 0.24) < 0)
    {
      Alpha = 0;
    }
    if ((Beta  / 0.24) < 0)
    {
      Beta = 0;
    }
    results->Gamma = Gamma;
    results->Beta = Beta;
    results->Alpha = Alpha;
    delay(10);
    return;
  }
  //Case Inbetween limits Minimum and Maximum XY
  if ( (RON + 4.6) <= MinLengthXY)
  {
    return;
  }
  if ( (RON + 4.6) >= MaxLengthXY)
  {
    return;
  }

  //Standard Case


  double RTW = z;//3
  double PhiTW = atan2(RTW, RON) * Con; //4
  double Rthree = sqrt(sq(RON) + sq(RTW));//5
  double PhiON = acos( ( sq(Tibia) - sq(Femur) - sq(Rthree) ) / (-2 * Tibia * Rthree)) * Con; //6
  Alpha = PhiTW - PhiON;//7
  double PhiThree = acos( ( sq(Rthree) - sq(Femur) - sq(Tibia) ) / (-2 * Femur * Tibia)) * Con; //8
  Beta = 180 - PhiThree;//9

  if (z >= 0)
  {
    Alpha = Alpha * -1;
    Beta = Beta * -1;
  }

  Alpha = Alpha + 90;
  Beta = Beta + 90;
  //Gamma = Gamma + 90;

  Gamma = Gamma - (leg->THOFF * 0.24);
  Alpha = Alpha - (leg->TOFF * 0.24);
  Beta = Beta - (leg->LOFF * 0.24);
  /*
    Serial.print(Gamma);
    Serial.print(" ");
    Serial.print(Alpha);
    Serial.print(" ");
    Serial.print(Beta);
    Serial.print("\n");
  */
  /*double d = legLength - Thigh;
    double Zoff = GroundClear - z;
    double R = sqrt(sq(d) + sq(Zoff));
    double angleON = acos(d/R) * (180.00/Pi);
    double angleTW = acos( (sq(Femur) + sq(R) - sq(Tibia) )/(2*Femur*R))*(180.00/Pi);
    double Alpha = angleON + angleTW;
    double Gamma = atan(x/y)*(180.00/Pi);
    double Beta = acos( (sq(Femur) + sq(Tibia) - sq(R))/ (2*Femur*Tibia)) *(180.00/Pi);
  */
  if ((Gamma  / 0.24) > MAX)
  {
    Gamma = MAX * 0.24;
    Gamma = Gamma - (leg->THOFF * 0.24);
  }
  if ((Alpha  / 0.24) > MAX)
  {
    Alpha = MAX * 0.24;
    Alpha = Alpha - (leg->TOFF * 0.24);
  }
  if ((Beta  / 0.24) > MAX)
  {
    Beta = MAX * 0.24;
    Beta = Beta - (leg->LOFF * 0.24);
  }
  if ((Gamma  / 0.24) < 0)
  {
    Gamma = 0;
  }
  if ((Alpha  / 0.24) < 0)
  {
    Alpha = 0;
  }
  if ((Beta  / 0.24) < 0)
  {
    Beta = 0;
  }
    results->Gamma = Gamma;
    results->Beta = Beta;
    results->Alpha = Alpha;
    delay(10);
}








void LegIK(struct Leg *leg, double x, double y, double z) {
  if (leg->x == x && leg->y == y && leg->z == z)
  {
    delay(10);
    return;
  }
  leg->x = x;
  leg->y = y;
  leg->z = z;
  double Femur = 6.15;
  double Thigh = 4.6;
  double Tibia = 12.09;

  double Gamma = 0;
  double Alpha = 0;
  double Beta = 0;
  //Special Cases
  double RON = sqrt(sq(x) + sq(y)) - Thigh; //1
  Gamma = atan2(y, x) * Con; //2
  //Case 1 X = 0 Z = +-max
  if ( (RON + 4.6) == MinLengthXY && z >= MaxLengthZ)
  {
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    Alpha = 180;
    Beta = 90;
    Gamma = Gamma - (leg->THOFF * 0.24);
    Alpha = Alpha - (leg->TOFF * 0.24);
    Beta = Beta - (leg->LOFF * 0.24);
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Alpha  / 0.24) > MAX)
    {
      Alpha = MAX * 0.24;
    }
    if ((Beta  / 0.24) > MAX)
    {
      Beta = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    if ((Alpha  / 0.24) < 0)
    {
      Alpha = 0;
    }
    if ((Beta  / 0.24) < 0)
    {
      Beta = 0;
    }
    //      Serial.print("GAMMA:");
    //      Serial.print((int)(Gamma / 0.24));
    //      Serial.print(" ");
    //      Serial.print("ALPHA:");
    //      Serial.print((int)(Alpha / 0.24));
    //      Serial.print(" ");
    //      Serial.print("BETA:");
    //      Serial.print((int)(Beta / 0.24));
    //      Serial.print(" \n");
    myse.moveServos(3, 300, leg->thID, (int)(Gamma / 0.24), leg->tID, (int)(Alpha / 0.24), leg->lID, (int)(Beta / 0.24));
    //
    //    myse.moveServo(  leg->thID, (int)(Gamma / 0.24),100);
    //    myse.moveServo(  leg->tID, (int)(Alpha / 0.24),100);
    //    myse.moveServo(  leg->lID, (int)(Beta / 0.24),100);
    delay(10);
    return;
  }
  //Case 2 Y = 0 Z = +-max
  if ( (RON + 4.6) == MinLengthXY && z >= MaxLengthZ * -1)
  {
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    Alpha = 0;
    Beta = 90;
    Gamma = Gamma - (leg->THOFF * 0.24);
    Alpha = Alpha - (leg->TOFF * 0.24);
    Beta = Beta - (leg->LOFF * 0.24);
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Alpha  / 0.24) > MAX)
    {
      Alpha = MAX * 0.24;
    }
    if ((Beta  / 0.24) > MAX)
    {
      Beta = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    if ((Alpha  / 0.24) < 0)
    {
      Alpha = 0;
    }
    if ((Beta  / 0.24) < 0)
    {
      Beta = 0;
    }
    //      Serial.print("GAMMA:");
    //      Serial.print((int)(Gamma / 0.24));
    //      Serial.print(" ");
    //      Serial.print("ALPHA:");
    //      Serial.print((int)(Alpha / 0.24));
    //      Serial.print(" ");
    //      Serial.print("BETA:");
    //      Serial.print((int)(Beta / 0.24));
    //      Serial.print(" \n");
    myse.moveServos(3, 300, leg->thID, (int)(Gamma / 0.24), leg->tID, (int)(Alpha / 0.24), leg->lID, (int)(Beta / 0.24));
    //    myse.moveServo(  leg->thID, (int)(Gamma / 0.24),100);
    //    myse.moveServo(  leg->tID, (int)(Alpha / 0.24),100);
    //    myse.moveServo(  leg->lID, (int)(Beta / 0.24),100);
    delay(10);
    return;
  }
  //Case 3 X = +-max Z = 0
  if ( (RON + 4.6) >= MaxLengthXY && z == 0 || (RON + 4.6) <= MaxLengthXY * -1 && z == 0)
  {
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    Alpha = 90;
    Beta = 90;
    Gamma = Gamma - (leg->THOFF * 0.24);
    Alpha = Alpha - (leg->TOFF * 0.24);
    Beta = Beta - (leg->LOFF * 0.24);
    if ((Gamma  / 0.24) > MAX)
    {
      Gamma = MAX * 0.24;
    }
    if ((Alpha  / 0.24) > MAX)
    {
      Alpha = MAX * 0.24;
    }
    if ((Beta  / 0.24) > MAX)
    {
      Beta = MAX * 0.24;
    }
    if ((Gamma  / 0.24) < 0)
    {
      Gamma = 0;
    }
    if ((Alpha  / 0.24) < 0)
    {
      Alpha = 0;
    }
    if ((Beta  / 0.24) < 0)
    {
      Beta = 0;
    }
    //      Serial.print("GAMMA:");
    //      Serial.print((int)(Gamma / 0.24));
    //      Serial.print(" ");
    //      Serial.print("ALPHA:");
    //      Serial.print((int)(Alpha / 0.24));
    //      Serial.print(" ");
    //      Serial.print("BETA:");
    //      Serial.print((int)(Beta / 0.24));
    //      Serial.print(" \n");
    myse.moveServos(3, 300, leg->thID, (int)(Gamma / 0.24), leg->tID, (int)(Alpha / 0.24), leg->lID, (int)(Beta / 0.24));
    //    myse.moveServo(  leg->thID, (int)(Gamma / 0.24),100);
    //    myse.moveServo(  leg->tID, (int)(Alpha / 0.24),100);
    //    myse.moveServo(  leg->lID, (int)(Beta / 0.24),100);
    delay(10);
    return;
  }
  //Case Inbetween limits Minimum and Maximum XY
  if ( (RON + 4.6) <= MinLengthXY)
  {
    return;
  }
  if ( (RON + 4.6) >= MaxLengthXY)
  {
    return;
  }

  //Standard Case


  double RTW = z;//3
  double PhiTW = atan2(RTW, RON) * Con; //4
  double Rthree = sqrt(sq(RON) + sq(RTW));//5
  double PhiON = acos( ( sq(Tibia) - sq(Femur) - sq(Rthree) ) / (-2 * Tibia * Rthree)) * Con; //6
  Alpha = PhiTW - PhiON;//7
  double PhiThree = acos( ( sq(Rthree) - sq(Femur) - sq(Tibia) ) / (-2 * Femur * Tibia)) * Con; //8
  Beta = 180 - PhiThree;//9

  if (z >= 0)
  {
    Alpha = Alpha * -1;
    Beta = Beta * -1;
  }

  Alpha = Alpha + 90;
  Beta = Beta + 90;
  //Gamma = Gamma + 90;

  Gamma = Gamma - (leg->THOFF * 0.24);
  Alpha = Alpha - (leg->TOFF * 0.24);
  Beta = Beta - (leg->LOFF * 0.24);
  /*
    Serial.print(Gamma);
    Serial.print(" ");
    Serial.print(Alpha);
    Serial.print(" ");
    Serial.print(Beta);
    Serial.print("\n");
  */
  /*double d = legLength - Thigh;
    double Zoff = GroundClear - z;
    double R = sqrt(sq(d) + sq(Zoff));
    double angleON = acos(d/R) * (180.00/Pi);
    double angleTW = acos( (sq(Femur) + sq(R) - sq(Tibia) )/(2*Femur*R))*(180.00/Pi);
    double Alpha = angleON + angleTW;
    double Gamma = atan(x/y)*(180.00/Pi);
    double Beta = acos( (sq(Femur) + sq(Tibia) - sq(R))/ (2*Femur*Tibia)) *(180.00/Pi);
  */
  if ((Gamma  / 0.24) > MAX)
  {
    Gamma = MAX * 0.24;
    Gamma = Gamma - (leg->THOFF * 0.24);
  }
  if ((Alpha  / 0.24) > MAX)
  {
    Alpha = MAX * 0.24;
    Alpha = Alpha - (leg->TOFF * 0.24);
  }
  if ((Beta  / 0.24) > MAX)
  {
    Beta = MAX * 0.24;
    Beta = Beta - (leg->LOFF * 0.24);
  }
  if ((Gamma  / 0.24) < 0)
  {
    Gamma = 0;
  }
  if ((Alpha  / 0.24) < 0)
  {
    Alpha = 0;
  }
  if ((Beta  / 0.24) < 0)
  {
    Beta = 0;
  }
  /*
    Serial.print(Gamma);
    Serial.print(" ");
    Serial.print(Alpha);
    Serial.print(" ");
    Serial.print(Beta);
    Serial.print("\n");
  */
  //      Serial.print("GAMMA:");
  //      Serial.print((int)(Gamma / 0.24));
  //      Serial.print(" ");
  //      Serial.print("ALPHA:");
  //      Serial.print((int)(Alpha / 0.24));
  //      Serial.print(" ");
  //      Serial.print("BETA:");
  //      Serial.print((int)(Beta / 0.24));
  //      Serial.print(" \n");
  myse.moveServos(3, 300, leg->thID, (int)(Gamma / 0.24), leg->tID, (int)(Alpha / 0.24), leg->lID, (int)(Beta / 0.24));

  //    myse.moveServo(  leg->thID, (int)(Gamma / 0.24),100);
  //    myse.moveServo(  leg->tID, (int)(Alpha / 0.24),100);
  //    myse.moveServo(  leg->lID, (int)(Beta / 0.24),100);
  delay(10);
}
void ShiftLegs(struct Main *Body)
{
  //Leg 2
  double offset = 7.778;
  double shiftBuffX = ( Body->TW->x * 0.707 ) - ( Body->TW->y * 0.707 );
  double shiftBuffY = ( Body->TW->x * 0.707 ) + ( Body->TW->y * 0.707 );
  Body->TW->x = shiftBuffX + offset;
  Body->TW->y = shiftBuffY + offset;
  delay(5);
  //Leg 1
  shiftBuffX = ( Body->ON->x * 0.707 ) + ( Body->ON->y * 0.707 );
  shiftBuffY = ( Body->ON->x * -0.707 ) + ( Body->ON->y * 0.707 );
  Body->ON->x = shiftBuffX - offset;
  Body->ON->y = shiftBuffY + offset;
  delay(5);
  //Leg 4
  shiftBuffX = ( Body->FOU->x * -0.707 ) - ( Body->FOU->y * 0.707 );
  shiftBuffY = ( Body->FOU->x * 0.707 ) + ( Body->FOU->y * -0.707 );
  Body->FOU->x = shiftBuffX + offset;
  Body->FOU->y = shiftBuffY - offset;
  delay(5);
  //Leg 3
  shiftBuffX = ( Body->THR->x * -0.707 ) + ( Body->THR->y * 0.707 );
  shiftBuffY = ( Body->THR->x * -0.707 ) + ( Body->THR->y * -0.707 );
  Body->THR->x = shiftBuffX - offset;
  Body->THR->y = shiftBuffY - offset;



  //  Serial.print("\nBeginLeg1: (");
  //  Serial.print(Body->ON->x);
  //  Serial.print(",");
  //  Serial.print(Body->ON->y);
  //  Serial.print(",");
  //  Serial.print(Body->ON->z);
  //
  //  Serial.print(")\nLeg2: (");
  //  Serial.print(Body->TW->x);
  //  Serial.print(",");
  //  Serial.print(Body->TW->y);
  //  Serial.print(",");
  //  Serial.print(Body->TW->z);
  //
  //  Serial.print(")\nLeg3: (");
  //  Serial.print(Body->THR->x);
  //  Serial.print(",");
  //  Serial.print(Body->THR->y);
  //  Serial.print(",");
  //  Serial.print(Body->THR->z);
  //
  //  Serial.print(")\nLeg4: (");
  //  Serial.print(Body->FOU->x);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->y);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->z);
  //  Serial.print(")\n");
}
void ShiftLegsBack(struct Main *Body)
{
  //Leg 1
  double offset = 7.778;
  Body->ON->x = Body->ON->x + offset;
  Body->ON->y = Body->ON->y - offset;
  double shiftBuffX = ( Body->ON->x * 0.707 ) - ( Body->ON->y * 0.707 );
  double shiftBuffY = ( Body->ON->x * 0.707 ) + ( Body->ON->y * 0.707 );
  Body->ON->x = shiftBuffX;
  Body->ON->y = shiftBuffY;
  //  Serial.print("\nLeg1: ");
  //  Serial.print(shiftBuffX);
  //  Serial.print(",");
  //  Serial.print(shiftBuffY);
  //  Serial.print("\n");
  delay(5);
  //Leg 2
  Body->TW->x = Body->TW->x - offset;
  Body->TW->y = Body->TW->y - offset;
  shiftBuffX = ( Body->TW->x * 0.707 ) + ( Body->TW->y * 0.707 );
  shiftBuffY = ( Body->TW->x * -0.707 ) + ( Body->TW->y * 0.707 );
  Body->TW->x = shiftBuffX;
  Body->TW->y = shiftBuffY;
  //  Serial.print("\nLeg2: ");
  //  Serial.print(shiftBuffX);
  //  Serial.print(",");
  //  Serial.print(shiftBuffY);
  //  Serial.print("\n");
  delay(5);
  //Leg 3
  Body->THR->x = Body->THR->x + offset;
  Body->THR->y = Body->THR->y + offset;
  shiftBuffX = ( Body->THR->x * -0.707 ) - ( Body->THR->y * 0.707 );
  shiftBuffY = ( Body->THR->x * 0.707 ) + ( Body->THR->y * -0.707 );
  Body->THR->x = shiftBuffX;
  Body->THR->y = shiftBuffY;
  //  Serial.print("\nLeg3: ");
  //  Serial.print(shiftBuffX);
  //  Serial.print(",");
  //  Serial.print(shiftBuffY);
  //  Serial.print("\n");
  delay(5);
  //Leg 4
  Body->FOU->x = Body->FOU->x - offset;
  Body->FOU->y = Body->FOU->y + offset;
  shiftBuffX = ( Body->FOU->x * -0.707 ) + ( Body->FOU->y * 0.707 );
  shiftBuffY = ( Body->FOU->x * -0.707 ) + ( Body->FOU->y * -0.707 );
  Body->FOU->x = shiftBuffX;
  Body->FOU->y = shiftBuffY;


  //  Serial.print("\nLeg4: ");
  //  Serial.print(shiftBuffX);
  //  Serial.print(",");
  //  Serial.print(shiftBuffY);
  //  Serial.print("\n");
  //debug
  //  Serial.print("\nEndLeg1: (");
  //  Serial.print(Body->ON->x);
  //  Serial.print(",");
  //  Serial.print(Body->ON->y);
  //  Serial.print(",");
  //  Serial.print(Body->ON->z);
  //
  //  Serial.print(")\nLeg2: (");
  //  Serial.print(Body->TW->x);
  //  Serial.print(",");
  //  Serial.print(Body->TW->y);
  //  Serial.print(",");
  //  Serial.print(Body->TW->z);
  //
  //  Serial.print(")\nLeg3: (");
  //  Serial.print(Body->THR->x);
  //  Serial.print(",");
  //  Serial.print(Body->THR->y);
  //  Serial.print(",");
  //  Serial.print(Body->THR->z);
  //
  //  Serial.print(")\nLeg4: (");
  //  Serial.print(Body->FOU->x);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->y);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->z);
  //  Serial.print(")\n");
}
void rotate(struct Leg *leg, double roll, double pitch, double yaw)
{
  double shiftBuffX = ( leg->x * cos(pitch) * cos(yaw) ) -
                      ( leg->y * cos(pitch) * sin(yaw) ) +
                      ( leg->z * sin(pitch) );

  double shiftBuffY = ( leg->x * ( (sin(roll) * sin(pitch) * cos(yaw) ) + ( cos(yaw) * sin(yaw) ) ) ) +
                      ( leg->y * ((sin(roll) * sin(yaw)) + cos(yaw) )) -
                      ( leg->z * sin(roll) * cos(pitch) );

  double shiftBuffZ = ( leg->x * ( (sin(roll) * sin(yaw) ) - ( cos(roll) * sin(pitch) * cos(yaw) ) ) ) +
                      ( leg->y * ((cos(roll) * sin(pitch) * sin(yaw)) + (sin(roll) * cos(yaw) ) ) ) +
                      ( leg->z * cos(roll) * sin(pitch) );

  leg->x = shiftBuffX;
  leg->y = shiftBuffY;
  leg->z = shiftBuffZ;
}

  struct AngleResults One;
  struct AngleResults Two;
  struct AngleResults Three;
  struct AngleResults Four;

void BodyIK(struct Main *Body, double x, double y, double z, double roll, double pitch, double yaw)
{
    Serial.print("\nBeginLeg1: (");
    Serial.print(One.Gamma/0.24);
    Serial.print(",");
    Serial.print(One.Alpha/0.24);
    Serial.print(",");
    Serial.print(One.Beta/0.24);

    Serial.print(")    (");
    Serial.print(One.Gamma);
    Serial.print(",");
    Serial.print(One.Alpha);
    Serial.print(",");
    Serial.print(One.Beta);
  
    Serial.print(")\nLeg2: (");
    Serial.print(Two.Gamma/0.24);
    Serial.print(",");
    Serial.print(Two.Alpha/0.24);
    Serial.print(",");
    Serial.print(Two.Beta/0.24);

    Serial.print(")    (");
    Serial.print(Two.Gamma);
    Serial.print(",");
    Serial.print(Two.Alpha);
    Serial.print(",");
    Serial.print(Two.Beta);
  
    Serial.print(")\nLeg3: (");
    Serial.print(Three.Gamma/0.24);
    Serial.print(",");
    Serial.print(Three.Alpha/0.24);
    Serial.print(",");
    Serial.print(Three.Beta/0.24);

    Serial.print(")    (");
    Serial.print(Three.Gamma);
    Serial.print(",");
    Serial.print(Three.Alpha);
    Serial.print(",");
    Serial.print(Three.Beta);
  
    Serial.print(")\nLeg4: (");
    Serial.print(Four.Gamma/0.24);
    Serial.print(",");
    Serial.print(Four.Alpha/0.24);
    Serial.print(",");
    Serial.print(Four.Beta/0.24);
        
    Serial.print(")    (");
    Serial.print(Four.Gamma);
    Serial.print(",");
    Serial.print(Four.Alpha);
    Serial.print(",");
    Serial.print(Four.Beta);
    
    Serial.print(")\n");
  if (x == 0 && y == 0 && z == 0)
  {
    return;
  }
  //  Serial.print("\nEndLeg1: (");
  //  Serial.print(Body->ON->x);
  //  Serial.print(",");
  //  Serial.print(Body->ON->y);
  //  Serial.print(",");
  //  Serial.print(Body->ON->z);
  //
  //  Serial.print(")\nLeg2: (");
  //  Serial.print(Body->TW->x);
  //  Serial.print(",");
  //  Serial.print(Body->TW->y);
  //  Serial.print(",");
  //  Serial.print(Body->TW->z);
  //
  //  Serial.print(")\nLeg3: (");
  //  Serial.print(Body->THR->x);
  //  Serial.print(",");
  //  Serial.print(Body->THR->y);
  //  Serial.print(",");
  //  Serial.print(Body->THR->z);
  //
  //  Serial.print(")\nLeg4: (");
  //  Serial.print(Body->FOU->x);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->y);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->z);
  //  Serial.print(")\n");
  ShiftLegs(Body);
  Body->x = Body->x + x;
  Body->ON->x = Body->ON->x - x;
  Body->TW->x = Body->TW->x - x;
  Body->THR->x = Body->THR->x - x;
  Body->FOU->x = Body->FOU->x - x;

  Body->y = Body->y + y;
  Body->ON->y = Body->ON->y + y;
  Body->TW->y = Body->TW->y + y;
  Body->THR->y = Body->THR->y - y;
  Body->FOU->y = Body->FOU->y + y;

  Body->z = Body->z + z;
  Body->ON->z = Body->ON->z + z;
  Body->TW->z = Body->TW->z + z;
  Body->THR->z = Body->THR->z + z;
  Body->FOU->z = Body->FOU->z + z;
  //  Serial.print("\nEndLeg1: (");
  //  Serial.print(Body->ON->x);
  //  Serial.print(",");
  //  Serial.print(Body->ON->y);
  //  Serial.print(",");
  //  Serial.print(Body->ON->z);
  //
  //  Serial.print(")\nLeg2: (");
  //  Serial.print(Body->TW->x);
  //  Serial.print(",");
  //  Serial.print(Body->TW->y);
  //  Serial.print(",");
  //  Serial.print(Body->TW->z);
  //
  //  Serial.print(")\nLeg3: (");
  //  Serial.print(Body->THR->x);
  //  Serial.print(",");
  //  Serial.print(Body->THR->y);
  //  Serial.print(",");
  //  Serial.print(Body->THR->z);
  //
  //  Serial.print(")\nLeg4: (");
  //  Serial.print(Body->FOU->x);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->y);
  //  Serial.print(",");
  //  Serial.print(Body->FOU->z);
  //  Serial.print(")\n");

    if(Body->roll != roll || Body->pitch != pitch || Body->yaw != yaw)
    {
      if(Body->roll != roll)
      {
        Body->roll = roll;
      }
      if(Body->pitch != pitch)
      {
        Body->pitch = pitch;
      }
      if(Body->yaw != yaw)
      {
        Body->yaw = yaw;
      }
      rotate(Body->ON, roll, pitch, yaw);
      rotate(Body->TW, roll, pitch, yaw);
      rotate(Body->THR, roll, pitch, yaw);
      rotate(Body->FOU, roll, pitch, yaw);
    }

  ShiftLegsBack(Body);
//  Serial.print("\nEndLeg1: (");
//  Serial.print(Body->ON->x);
//  Serial.print(",");
//  Serial.print(Body->ON->y);
//  Serial.print(",");
//  Serial.print(Body->ON->z);
//
//  Serial.print(")\nLeg2: (");
//  Serial.print(Body->TW->x);
//  Serial.print(",");
//  Serial.print(Body->TW->y);
//  Serial.print(",");
//  Serial.print(Body->TW->z);
//
//  Serial.print(")\nLeg3: (");
//  Serial.print(Body->THR->x);
//  Serial.print(",");
//  Serial.print(Body->THR->y);
//  Serial.print(",");
//  Serial.print(Body->THR->z);
//
//  Serial.print(")\nLeg4: (");
//  Serial.print(Body->FOU->x);
//  Serial.print(",");
//  Serial.print(Body->FOU->y);
//  Serial.print(",");
//  Serial.print(Body->FOU->z);
//  Serial.print(")\n");
  //X
  if (Body->ON->x < -13)
  {
    Body->ON->x = -13;
  }
  if (Body->ON->x > 13)
  {
    Body->ON->x = 13;
  }

  if (Body->TW->x < -13)
  {
    Body->TW->x = -13;
  }
  if (Body->TW->x > 13)
  {
    Body->TW->x = 13;
  }

  if (Body->THR->x < -13)
  {
    Body->THR->x = -13;
  }
  if (Body->THR->x > 13)
  {
    Body->THR->x = 13;
  }

  if (Body->FOU->x < -13)
  {
    Body->FOU->x = -13;
  }
  if (Body->FOU->x > 13)
  {
    Body->FOU->x = 13;
  }
  //Y
  if (Body->ON->y < 5)
  {
    Body->ON->y = 5;
  }
  if (Body->ON->y > 14)
  {
    Body->ON->y = 14;
  }

  if (Body->TW->y < 5)
  {
    Body->TW->y = 5;
  }
  if (Body->TW->y > 14)
  {
    Body->TW->y = 14;
  }

  if (Body->THR->y < 5)
  {
    Body->THR->y = 5;
  }
  if (Body->THR->y > 14)
  {
    Body->THR->y = 14;
  }

  if (Body->FOU->y < 5)
  {
    Body->FOU->y = 5;
  }
  if (Body->FOU->y > 14)
  {
    Body->FOU->y = 14;
  }

  //Z
  if (Body->ON->z < 0)
  {
    Body->ON->z = 0;
  }
  if (Body->ON->z > 15)
  {
    Body->ON->z = 15;
  }

  if (Body->TW->z < 0)
  {
    Body->TW->z = 0;
  }
  if (Body->TW->z > 15)
  {
    Body->TW->z = 15;
  }

  if (Body->THR->z < 0)
  {
    Body->THR->z = 0;
  }
  if (Body->THR->z > 15)
  {
    Body->THR->z = 15;
  }

  if (Body->FOU->z < 0)
  {
    Body->FOU->z = 0;
  }
  if (Body->FOU->z > 15)
  {
    Body->FOU->z = 15;
  }
  double buffx = Body->ON->x;
  double buffy = Body->ON->y;
  double buffz = Body->ON->z;
  Body->ON->x = 0;
  Body->ON->y = 7;
  Body->ON->z = 12;
  LegIK(Body->ON, buffx, buffy, buffz, &One);
  buffx = Body->TW->x;
  buffy = Body->TW->y;
  buffz = Body->TW->z;
  Body->TW->x = 0;
  Body->TW->y = 7;
  Body->TW->z = 12;
  LegIK(Body->TW, buffx, buffy, buffz, &Two);
  buffx = Body->THR->x;
  buffy = Body->THR->y;
  buffz = Body->THR->z;
  Body->THR->x = 0;
  Body->THR->y = -7;
  Body->THR->z = -12;
  LegIK(Body->THR, buffx, buffy, buffz, &Three);
  buffx = Body->FOU->x;
  buffy = Body->FOU->y;
  buffz = Body->FOU->z;
  Body->FOU->x = 0;
  Body->FOU->y = -7;
  Body->FOU->z = -12;
  LegIK(Body->FOU, buffx, buffy, buffz, &Four);
  delay(10);

  myse.moveServos(12, 300, Body->ON->thID, (int)(One.Gamma / 0.24), Body->ON->tID, (int)(One.Alpha / 0.24), Body->ON->lID, (int)(One.Beta / 0.24),
                           Body->TW->thID, (int)(Two.Gamma / 0.24), Body->TW->tID, (int)(Two.Alpha / 0.24), Body->TW->lID, (int)(Two.Beta / 0.24),
                           Body->THR->thID, (int)(Three.Gamma / 0.24), Body->THR->tID, (int)(Three.Alpha / 0.24), Body->THR->lID, (int)(Three.Beta / 0.24),
                           Body->FOU->thID, (int)(Three.Gamma / 0.24), Body->FOU->tID, (int)(Three.Alpha / 0.24), Body->FOU->lID, (int)(Three.Beta / 0.24));
//    Serial.print("\nBeginLeg1: (");
//    Serial.print(One.Gamma);
//    Serial.print(",");
//    Serial.print(One.Alpha);
//    Serial.print(",");
//    Serial.print(One.Beta);
//  
//    Serial.print(")\nLeg2: (");
//    Serial.print(Two.Gamma);
//    Serial.print(",");
//    Serial.print(Two.Alpha);
//    Serial.print(",");
//    Serial.print(Two.Beta);
//  
//    Serial.print(")\nLeg3: (");
//    Serial.print(Three.Gamma);
//    Serial.print(",");
//    Serial.print(Three.Alpha);
//    Serial.print(",");
//    Serial.print(Three.Beta);
//  
//    Serial.print(")\nLeg4: (");
//    Serial.print(Four.Gamma);
//    Serial.print(",");
//    Serial.print(Four.Alpha);
//    Serial.print(",");
//    Serial.print(Four.Beta);
//    Serial.print(")\n");
  return;
}


#define ID1   1
#define ID2   2
#define ID3   3
#define ID4   4
#define ID5   5
#define ID6   6
#define ID7   7
#define ID8   8
#define ID9   9
#define ID10  10
#define ID11  11
#define ID12  12
#define MAX 700
#define MIN 0
const int SW_pin = 2; // digital pin connected to switch output
const int X_pin = 0; // analog pin connected to X output
const int Y_pin = 1; // analog pin connected to Y output
const int Z_pin = 2;// analog pin connected to Z output

void setup() {
  pinMode(13, OUTPUT);
  pinMode(SW_pin, INPUT);
  digitalWrite(SW_pin, HIGH);
  Serial1.begin(9600);
  while (!Serial);
  digitalWrite(13, HIGH);
  Serial.begin(115200);
#if !defined(__MIPSEL__)
  while (!Serial); // Wait for serial port to connect - used on Leonardo, Teensy and other boards with built-in USB CDC serial connection
#endif
  if (Usb.Init() == -1) {
    Serial.print(F("\r\nOSC did not start"));
    while (1); // Halt
  }
  Serial.print(F("\r\nPS4 USB Library Started"));
}
int process = 0;
double x = 0;
double y = 7;
double z = 11;
void loop() {
  // put your main code here, to run repeatedly:
  Usb.Task();
  if (PS4.connected()) {
    if (process != 5 && PS4.getButtonClick(SQUARE)) {
      process++;
      if (process > 4)
      {
        process = 5;
        x = 0;
        y = 0;
        z = 0;
      }
    }
    if (process != 5 && PS4.getButtonClick(CIRCLE)) {
      process--;
      if (process < 0)
      {
        process = 5;
        x = 0;
        y = 0;
        z = 0;
      }
    } if (process != 5 && PS4.getButtonClick(UP)) {
      z++;
      if (z > 12)
      {
        z = 12;
      }
    }
    if (process != 5 && PS4.getButtonClick(DOWN)) {
      z--;
      if (z < 0)
      {
        z = 0;
      }
    }
    if (process != 5 && PS4.getButtonClick(LEFT)) {
      x--;
      if (x < -15)
      {
        x = -15;
      }
    }
    if (process != 5 && PS4.getButtonClick(RIGHT)) {
      x++;
      if (x > 15)
      {
        x = 15;
      }
    }
    if (process != 5 && PS4.getButtonClick(TRIANGLE)) { //Forward
      y++;
      if (y > 14)
      {
        y = 14;
      }
    }
    if (process != 5 && PS4.getButtonClick(CROSS)) { //Backward
      y--;
      if (y < 7)
      {
        y = 7;
      }
    }
    //Following is for the body IK
    if (process == 5 && PS4.getButtonClick(SQUARE)) {
      process++;
      if (process > 5)
      {
        process = 0;
        x = 0;
        y = 7;
        z = 12;
      }
    }
    if (process == 5 && PS4.getButtonClick(CIRCLE)) {
      process--;
      x = 0;
      y = 7;
      z = 12;
    } if (process == 5 && PS4.getButtonClick(UP)) {
      z = 0.1;
      if (z > 1)
      {
        z = 0.1;
      }
    }
    if (process == 5 && PS4.getButtonClick(DOWN)) {
      z = -0.1;
      if (z < -1)
      {
        z = -0.1;
      }
    }
    if (process == 5 && PS4.getButtonClick(LEFT)) {
      x = -0.1;
      if (x < -1)
      {
        x = -0.1;
      }
    }
    if (process == 5 && PS4.getButtonClick(RIGHT)) {
      x = 0.1;
      if (x > 1)
      {
        x = 0.1;
      }
    }
    if (process == 5 && PS4.getButtonClick(TRIANGLE)) { //Forward
      y = 0.1;
      if (y > 1)
      {
        y = 0.1;
      }
    }
    if (process == 5 && PS4.getButtonClick(CROSS)) { //Backward
      y = -0.1;
      if (y < -1)
      {
        y = -0.1;
      }
    }
  }
  Serial.print(process);
  Serial.print("\n");
  Serial.print(x);
  Serial.print("\n");
  Serial.print(y);
  Serial.print("\n");
  Serial.print(z);
  Serial.print("\n");
  switch (process) {
    case 1:
      LegIK(&ON, x, y, z);
      //delay(1000);
      break;
    case 2:
      LegIK(&TW, x, y, z);
      //delay(1000);
      break;
    case 3:
      LegIK(&THR, x, y, z);
      //delay(1000);
      break;
    case 4:
      LegIK(&FOU, x, y, z);
      //delay(1000);
      break;
    case 5:
      BodyIK(&Body, x, y, z, 0, 0, 0);
      x = 0;
      y = 0;
      z = 0;
      break;
    case 6:
      LegIK(&ON, 0, 7, 12);
      delay(1000);
      LegIK(&ON, 8, 7, 5);
      delay(1000);
      LegIK(&ON, 8, 7, 12);
      delay(1000);
      LegIK(&ON, 0, 7, 12);
      delay(1000);
      LegIK(&TW, 0, 7, 12);
      delay(1000);
      LegIK(&TW, -8, 7, 5);
      delay(1000);
      LegIK(&TW, -8, 7, 12);
      delay(1000);
      LegIK(&TW, 0, 7, 12);
      delay(1000);
      LegIK(&THR, 0, 7, 12);
      delay(1000);
      LegIK(&THR, -8, 7, 5);
      delay(1000);
      LegIK(&THR, -8, 7, 12);
      delay(1000);
      LegIK(&THR, 0, 7, 12);
      delay(1000);
      LegIK(&FOU, 0, 7, 12);
      delay(1000);
      LegIK(&FOU, 8, 7, 5);
      delay(1000);
      LegIK(&FOU, 8, 7, 12);
      delay(1000);
      LegIK(&FOU, 0, 7, 12);
      delay(1000);
      break;//NEEDS GRIP


  }

}
