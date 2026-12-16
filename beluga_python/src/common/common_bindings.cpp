// Copyright 2026 Ekumen, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <pybind11/chrono.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <beluga_estimation/common/error.hpp>
#include <beluga_estimation/common/interval.hpp>
#include <beluga_estimation/common/random.hpp>
#include <beluga_estimation/common/slice.hpp>
#include <beluga_estimation/common/types.hpp>
#include <beluga_python/common/error.hpp>
#include <beluga_python/common/reset_wrapper.hpp>

namespace py = pybind11;

namespace beluga_python {

/// @brief Base Python exception type for recoverable Beluga failures.
struct BelugaException : public std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct BusyException : public BelugaException {
  using BelugaException::BelugaException;
};

struct InterruptedException : public BelugaException {
  using BelugaException::BelugaException;
};

struct TimeoutException : public BelugaException {
  using BelugaException::BelugaException;
};

struct FailureException : public BelugaException {
  using BelugaException::BelugaException;
};

/// @brief Converts a Beluga error tree into the public Python Error object.
py::object ToPythonError(const beluga_estimation::Error& err) {
  py::object common = py::module_::import("beluga_python.common");
  py::object result = common.attr("Error")(err.GetCode(), err.GetDescription());
  if (err.GetCause() != nullptr) {
    result.attr("cause") = ToPythonError(*err.GetCause());
  }
  py::list side_effects;
  for (const auto& side_effect : err.GetSideEffects()) {
    side_effects.append(ToPythonError(side_effect));
  }
  result.attr("side_effects") = side_effects;
  return result;
}

[[noreturn]] void RaiseBelugaError(const beluga_estimation::Error& err) {
  py::object common = py::module_::import("beluga_python.common");
  py::object err_cls;
  switch (err.GetCode()) {
    case beluga_estimation::Error::kBusy:
      err_cls = common.attr("BusyError");
      break;
    case beluga_estimation::Error::kInterrupted:
      err_cls = common.attr("InterruptedError");
      break;
    case beluga_estimation::Error::kTimeout:
      err_cls = common.attr("TimeoutError");
      break;
    case beluga_estimation::Error::kFailure:
    default:
      err_cls = common.attr("FailureError");
      break;
  }
  py::object cause_obj = py::none();
  if (err.GetCause() != nullptr) {
    cause_obj = ToPythonError(*err.GetCause());
  }
  py::list side_effects_list;
  for (const auto& se : err.GetSideEffects()) {
    side_effects_list.append(ToPythonError(se));
  }
  py::object exc = err_cls(err.GetDescription(), cause_obj, side_effects_list);
  PyErr_SetObject(reinterpret_cast<PyObject*>(err_cls.ptr()), exc.ptr());
  throw py::error_already_set();
}

/// @brief Registers common errors, wrappers, enums, and utility types.
void init_common_bindings(py::module_& m) {
  // --------------------------------------------------------------------------
  // Python Exception Hierarchy for Beluga Errors
  // --------------------------------------------------------------------------
  py::exception<BelugaException> beluga_err(m, "BelugaError", PyExc_RuntimeError);
  py::exception<BusyException> busy_err(m, "BusyError", beluga_err.ptr());
  py::exception<InterruptedException> interrupted_err(m, "InterruptedError", beluga_err.ptr());
  py::exception<TimeoutException> timeout_err(m, "TimeoutError", beluga_err.ptr());
  py::exception<FailureException> failure_err(m, "FailureError", beluga_err.ptr());

  beluga_err.attr("__init__") = py::cpp_function(
      [](py::object self, py::object code, std::string description = "", py::object cause = py::none(),
         py::object side_effects = py::none()) {
        py::module_::import("builtins").attr("RuntimeError").attr("__init__")(self, description);
        self.attr("code") = code;
        self.attr("description") = description;
        self.attr("cause") = cause;
        self.attr("side_effects") = side_effects.is_none() ? py::list() : side_effects;
      },
      py::is_method(beluga_err), py::arg("code"), py::arg("description") = "", py::arg("cause") = py::none(),
      py::arg("side_effects") = py::none());

  beluga_err.attr("__repr__") = py::cpp_function([](py::object self) {
    return self.attr("__class__").attr("__name__").cast<std::string>() +
           "(code=" + py::repr(self.attr("code")).cast<std::string>() +
           ", description=" + py::repr(self.attr("description")).cast<std::string>() + ")";
  });

  busy_err.attr("__init__") = py::cpp_function(
      [](py::object self, std::string description = "", py::object cause = py::none(),
         py::object side_effects = py::none()) {
        py::module_::import("beluga_python.common")
            .attr("BelugaError")
            .attr("__init__")(self, beluga_estimation::Error::kBusy, description, cause, side_effects);
      },
      py::is_method(busy_err), py::arg("description") = "", py::arg("cause") = py::none(),
      py::arg("side_effects") = py::none());

  interrupted_err.attr("__init__") = py::cpp_function(
      [](py::object self, std::string description = "", py::object cause = py::none(),
         py::object side_effects = py::none()) {
        py::module_::import("beluga_python.common")
            .attr("BelugaError")
            .attr("__init__")(self, beluga_estimation::Error::kInterrupted, description, cause, side_effects);
      },
      py::is_method(interrupted_err), py::arg("description") = "", py::arg("cause") = py::none(),
      py::arg("side_effects") = py::none());

  timeout_err.attr("__init__") = py::cpp_function(
      [](py::object self, std::string description = "", py::object cause = py::none(),
         py::object side_effects = py::none()) {
        py::module_::import("beluga_python.common")
            .attr("BelugaError")
            .attr("__init__")(self, beluga_estimation::Error::kTimeout, description, cause, side_effects);
      },
      py::is_method(timeout_err), py::arg("description") = "", py::arg("cause") = py::none(),
      py::arg("side_effects") = py::none());

  failure_err.attr("__init__") = py::cpp_function(
      [](py::object self, std::string description = "", py::object cause = py::none(),
         py::object side_effects = py::none()) {
        py::module_::import("beluga_python.common")
            .attr("BelugaError")
            .attr("__init__")(self, beluga_estimation::Error::kFailure, description, cause, side_effects);
      },
      py::is_method(failure_err), py::arg("description") = "", py::arg("cause") = py::none(),
      py::arg("side_effects") = py::none());

  // --------------------------------------------------------------------------
  // Error & Code
  // --------------------------------------------------------------------------
  py::enum_<beluga_estimation::Error::Code> code_enum(m, "Code");
  code_enum.value("kBusy", beluga_estimation::Error::kBusy)
      .value("kInterrupted", beluga_estimation::Error::kInterrupted)
      .value("kTimeout", beluga_estimation::Error::kTimeout)
      .value("kFailure", beluga_estimation::Error::kFailure)
      .export_values();

  py::class_<beluga_estimation::Error> error_cls(m, "Error");
  error_cls.attr("Code") = code_enum;

  error_cls.def(py::init<>())
      .def(py::init<beluga_estimation::Error::Code>(), py::arg("code"))
      .def(py::init<std::string>(), py::arg("description"))
      .def(py::init<beluga_estimation::Error::Code, std::string>(), py::arg("code"), py::arg("description"))
      .def("GetCode", &beluga_estimation::Error::GetCode)
      .def("GetDescription", &beluga_estimation::Error::GetDescription)
      .def(
          "GetCause",
          [](const beluga_estimation::Error& self) -> const beluga_estimation::Error* { return self.GetCause(); },
          py::return_value_policy::reference_internal)
      .def(
          "GetSideEffects",
          [](py::object self) -> py::list {
            const auto& error = self.cast<const beluga_estimation::Error&>();
            py::list result;
            for (const auto& se : error.GetSideEffects()) {
              result.append(py::cast(&se, py::return_value_policy::reference_internal, self));
            }
            return result;
          })
      .def("RaiseException", [](const beluga_estimation::Error& self) { RaiseBelugaError(self); })
      .def(
          "__eq__", [](const beluga_estimation::Error& lhs, const beluga_estimation::Error& rhs) { return lhs == rhs; })
      .def("__repr__", [](const beluga_estimation::Error& self) {
        std::ostringstream ss;
        ss << self;
        return ss.str();
      });

  // --------------------------------------------------------------------------
  // contiguous_slice & Disjoint
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::contiguous_slice>(m, "contiguous_slice")
      .def(py::init<>())
      .def(
          py::init<std::optional<std::size_t>, std::optional<std::size_t>>(), py::arg("start") = std::nullopt,
          py::arg("end") = std::nullopt)
      .def_readwrite("start", &beluga_estimation::contiguous_slice::start)
      .def_readwrite("end", &beluga_estimation::contiguous_slice::end)
      .def_static("From", &beluga_estimation::contiguous_slice::From, py::arg("start"))
      .def_static("Until", &beluga_estimation::contiguous_slice::Until, py::arg("end"))
      .def_static("Span", &beluga_estimation::contiguous_slice::Span, py::arg("start"), py::arg("count"))
      .def(
          "__eq__",
          [](const beluga_estimation::contiguous_slice& lhs, const beluga_estimation::contiguous_slice& rhs) {
            return lhs.start == rhs.start && lhs.end == rhs.end;
          })
      .def("__repr__", [](const beluga_estimation::contiguous_slice& self) {
        std::ostringstream ss;
        ss << "contiguous_slice(start=";
        if (self.start) {
          ss << *self.start;
        } else {
          ss << "None";
        }
        ss << ", end=";
        if (self.end) {
          ss << *self.end;
        } else {
          ss << "None";
        }
        ss << ")";
        return ss.str();
      });

  m.def(
      "Disjoint",
      [](const std::vector<beluga_estimation::contiguous_slice>& slices) -> bool {
        return beluga_estimation::disjoint(slices);
      },
      py::arg("slices"));

  // --------------------------------------------------------------------------
  // TimeInterval
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::TimeInterval>(m, "TimeInterval")
      .def_static("Closed", &beluga_estimation::TimeInterval::Closed, py::arg("lower"), py::arg("upper"))
      .def_static("Open", &beluga_estimation::TimeInterval::Open, py::arg("lower"), py::arg("upper"))
      .def_static("Between", &beluga_estimation::TimeInterval::Between, py::arg("lower"), py::arg("upper"))
      .def_static(
          "RightOpen",
          [](beluga_estimation::TimePoint lower, std::optional<beluga_estimation::TimePoint> upper) {
            return beluga_estimation::TimeInterval::RightOpen(lower, upper);
          },
          py::arg("lower"), py::arg("upper") = std::nullopt)
      .def_static(
          "LeftOpen",
          [](std::optional<beluga_estimation::TimePoint> lower, beluga_estimation::TimePoint upper) {
            return beluga_estimation::TimeInterval::LeftOpen(lower, upper);
          },
          py::arg("lower"), py::arg("upper"))
      .def_static("From", &beluga_estimation::TimeInterval::From, py::arg("start"))
      .def_static("Until", &beluga_estimation::TimeInterval::Until, py::arg("end"))
      .def(
          "Contains",
          [](const beluga_estimation::TimeInterval& self, beluga_estimation::TimePoint tp) -> bool {
            if (self.lower_bound) {
              if (self.lower_bound->closed) {
                if (tp < self.lower_bound->value) {
                  return false;
                }
              } else {
                if (tp <= self.lower_bound->value) {
                  return false;
                }
              }
            }
            if (self.upper_bound) {
              if (self.upper_bound->closed) {
                if (tp > self.upper_bound->value) {
                  return false;
                }
              } else {
                if (tp >= self.upper_bound->value) {
                  return false;
                }
              }
            }
            return true;
          },
          py::arg("tp"));

  // --------------------------------------------------------------------------
  // RandomNumberGenerator / 64 / 32
  // --------------------------------------------------------------------------
  py::class_<beluga_estimation::RandomNumberGenerator>(m, "RandomNumberGenerator")
      .def(py::init<>())
      .def(py::init<std::uint64_t>(), py::arg("seed"))
      .def("__call__", &beluga_estimation::RandomNumberGenerator::operator())
      .def_static("Min", &beluga_estimation::RandomNumberGenerator::min)
      .def_static("Max", &beluga_estimation::RandomNumberGenerator::max);

  m.attr("RandomNumberGenerator64") = m.attr("RandomNumberGenerator");

  py::class_<beluga_estimation::RandomNumberGenerator32>(m, "RandomNumberGenerator32")
      .def(py::init<>())
      .def(py::init<std::uint32_t>(), py::arg("seed"))
      .def("__call__", &beluga_estimation::RandomNumberGenerator32::operator())
      .def_static("Min", &beluga_estimation::RandomNumberGenerator32::min)
      .def_static("Max", &beluga_estimation::RandomNumberGenerator32::max);

  // --------------------------------------------------------------------------
  // ResetOnUseWrapper
  // --------------------------------------------------------------------------
  py::class_<PyResetOnUseWrapper>(m, "ResetOnUseWrapper")
      .def(py::init<py::object>(), py::arg("data"))
      .def("IsValid", &PyResetOnUseWrapper::IsValid)
      .def("Data", &PyResetOnUseWrapper::Data)
      .def("Consume", &PyResetOnUseWrapper::Consume)
      .def("Reset", &PyResetOnUseWrapper::Reset)
      .def("Address", &PyResetOnUseWrapper::Address);
}

}  // namespace beluga_python
