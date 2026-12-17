#pragma once
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "ctre/phoenix6/TalonFXS.hpp"

namespace chargerlib::ctre {
using TalonFXSMotorIO = BasicTalonMotorIO<::ctre::phoenix6::hardware::TalonFXS,
                                        ::ctre::phoenix6::configs::TalonFXSConfiguration>;
}
