/******************************************************************************
Copyright (c) 2020, Farbod Farshidian. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#pragma once

#include <memory>
#include <stdexcept>

#include <ocs2_core/cost/QuadraticStateInputCost.h>

namespace ocs2
{
    namespace mobile_manipulator
    {
        class QuadraticInputCost final : public QuadraticStateInputCost
        {
        public:
            QuadraticInputCost(matrix_t Q, matrix_t R, vector_t nominalState)
                : QuadraticStateInputCost(std::move(Q), std::move(R)),
                  nominalStatePtr_(std::make_shared<vector_t>(std::move(nominalState)))
            {
            }

            ~QuadraticInputCost() override = default;

            QuadraticInputCost(const QuadraticInputCost& rhs) = default;
            QuadraticInputCost* clone() const override { return new QuadraticInputCost(*this); }

            /**
             * Capture the posture held when a new OCS2 session starts.
             * Copies made by the solver intentionally share this snapshot.
             * The controller only updates it while the MPC worker is stopped.
             */
            void setNominalState(const vector_t& nominalState)
            {
                if (nominalState.size() != nominalStatePtr_->size())
                {
                    throw std::invalid_argument("QuadraticInputCost nominal-state dimension mismatch");
                }
                *nominalStatePtr_ = nominalState;
            }

            std::pair<vector_t, vector_t> getStateInputDeviation(scalar_t time, const vector_t& state,
                                                                 const vector_t& input,
                                                                 const TargetTrajectories& targetTrajectories)
            const override
            {
                const vector_t stateDeviation = state - *nominalStatePtr_;
                const vector_t inputDeviation = input - targetTrajectories.getDesiredInput(time);
                return {stateDeviation, inputDeviation};
            }

        private:
            std::shared_ptr<vector_t> nominalStatePtr_;
        };
    } // namespace mobile_manipulator
} // namespace ocs2
