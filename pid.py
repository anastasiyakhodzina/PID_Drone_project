class PID:
    def __init__(
            self, gain_prop: float, gain_int: float, gain_der: float, sensor_period: float,
            output_limits: tuple[float, float]
            ):
        self.gain_prop = gain_prop
        self.gain_der = gain_der
        self.gain_int = gain_int
        self.sensor_period = sensor_period
        # TODO: define additional attributes you might need
        self.integral_sum = 0.0
        self.output_limits = output_limits
        self.e_previous = 0.0
        # END OF TODO


    # TODO: implement function which computes the output signal
    # The controller should output only in the range of output_limits
    def output_signal(self, commanded_variable: float, sensor_readings: list[float]) -> float:
        # I will use following formulas:
        # e(z) = H - z
        e = commanded_variable - sensor_readings[-2]

        #F_p = k_prop * e(z) + k_der * e'(z) + k_int * integral( e(z) )dt

        #Proportional term
        prop_part = self.gain_prop * e

        #Derative term
        # derative = (current_error - last_error) / dt
        e_derative = (e - self.e_previous) / self.sensor_period
        der_part = self.gain_der * e_derative

        #Integral term
        # integral = sum of errors over time
        int_part = 0.0
        if self.gain_int >0:
            self.integral_sum += e * self.sensor_period

            #bounding integral
            limit = max(abs(self.output_limits[0]), abs(self.output_limits[1]))

            integrator_limit = limit / self.gain_int

            if self.integral_sum > integrator_limit:
                self.integral_sum = integrator_limit
            elif self.integral_sum < -integrator_limit:
                self.integral_sum = -integrator_limit

            int_part = self.gain_int * self.integral_sum

        #Final output
        F_p = prop_part + der_part + int_part
        #checking boundaries
        min_lim, max_lim = self.output_limits
        if F_p > max_lim:
            F_p = max_lim
        elif F_p < min_lim:
            F_p = min_lim

        self.e_previous = e

        return F_p
    # END OF TODO
