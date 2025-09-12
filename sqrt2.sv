/**
 * @module sqrt2
 * @brief Calculates the square root of a 16-bit half-precision floating-point number.
 *
 * This module implements a non-restoring square root algorithm for half-precision
 * floating-point numbers (IEEE 754-2008 binary16 format). It handles normal numbers,
 * subnormal numbers, zeros, infinities, and NaNs.
 *
 * The calculation is performed over several clock cycles, controlled by the ENABLE signal.
 */
module sqrt2(
    inout   wire [15:0] IO_DATA,
    output  wire        IS_NAN,
    output  wire        IS_PINF,
    output  wire        IS_NINF,
    output  wire        RESULT,
    input   wire        CLK,
    input   wire        ENABLE
);

    // Constant definitions for half-precision floating-point format.
    localparam IO_WIDTH            = 16;
    localparam SIGN_IDX            = 15;
    localparam EXP_MSB_IDX         = 14;
    localparam EXP_LSB_IDX         = 10;
    localparam MANT_MSB_IDX        = 9;
    localparam MANT_LSB_IDX        = 0;

    // Constants for exponent manipulation.
    localparam EXP_WIDTH          = 6;
    localparam EXP_BIAS_6         = 6'd15; // Bias for 5-bit exponent (stored in 6 bits).
    localparam EXP_ZERO           = 6'd0;
    localparam EXP_ONE            = 6'd1;

    localparam EXP5_WIDTH         = 5;
    localparam EXP5_ALL_ONES      = 5'h1F; // Represents NaN/Infinity in a 5-bit exponent.

    // Constants for mantissa manipulation.
    localparam MANT_WIDTH         = 24; // Extended mantissa width for internal calculations.
    localparam MANT_IMPLICIT_POS  = 10; // Position of the implicit '1' for normal numbers.
    localparam MANT_PAIR_MSB      = 11;
    localparam MANT_PAIR_LSB      = 10;
    localparam MANT_ZERO_10       = 10'd0;
    localparam MANT_ZERO_24       = 24'd0;
    localparam MANT_ONE_24        = 24'd1;

    // Constants for iteration control.
    localparam CYCLE_WIDTH        = 8;
    localparam CYCLE_ZERO         = 8'd0;
    localparam CYCLE_ONE          = 8'd1;

    localparam ITER_WIDTH         = 8;
    localparam ITER_ZERO          = 8'd0;
    localparam ITER_ONE           = 8'd1;
    localparam ITER_FINAL_LIMIT   = 8'h0B; // Number of iterations needed for 11 bits of precision.

    // Shift constants.
    localparam SHIFT_ONE          = 1;
    localparam SHIFT_TWO          = 2;

    localparam ZERO_15            = 15'd0;

    // Constants for NaN handling.
    localparam QUIET_NAN_CONST    = 16'hFE00; // A specific quiet NaN pattern.
    localparam QNAN_MSB_MASK      = 16'h0200; // Mask to set the quiet bit in a NaN.
    localparam HIGHZ_16           = 16'hzzzz; // High-impedance state for the IO bus.

    localparam BIT_ZERO           = 1'b0;
    localparam BIT_ONE            = 1'b1;

    // Helper function to check for Infinity.
    function is_inf_h;
        input [EXP5_WIDTH-1:0] exponent_part;
        input [9:0] mantissa_part;
        begin
            is_inf_h = (exponent_part == EXP5_ALL_ONES) && (mantissa_part == MANT_ZERO_10);
        end
    endfunction

    // Helper function to check for NaN.
    function is_nan_h;
        input [EXP5_WIDTH-1:0] exponent_part;
        input [9:0] mantissa_part;
        begin
            is_nan_h = (exponent_part == EXP5_ALL_ONES) && (mantissa_part != MANT_ZERO_10);
        end
    endfunction

    // Function to mute a NaN (qNaN -> qNaN, sNaN -> qNaN)
    function [IO_WIDTH-1:0] quietify_nan;
        input [IO_WIDTH-1:0] nan_value;
        begin
            quietify_nan = nan_value | QNAN_MSB_MASK;
        end
    endfunction

    /**
     * @function adjust_exp_for_sqrt
     * @brief Adjusts the exponent for the square root calculation.
     * The formula for sqrt(A * 2^E) is sqrt(A) * 2^(E/2).
     * The new biased exponent E' = (E - bias)/2 + bias.
     * This simplifies to E' = (E + bias)/2.
     * If E is odd, we adjust the mantissa and exponent: sqrt(A * 2^E) = sqrt(2A * 2^(E-1)).
     */
    function [EXP_WIDTH-1:0] adjust_exp_for_sqrt;
        input [EXP_WIDTH-1:0] exponent_in;
        input                 is_exponent_even;
        begin
            if (exponent_in < EXP_BIAS_6) begin
                adjust_exp_for_sqrt = EXP_BIAS_6 - ((EXP_BIAS_6 - exponent_in) >> SHIFT_ONE) - is_exponent_even;
            end else begin
                adjust_exp_for_sqrt = EXP_BIAS_6 + ((exponent_in - EXP_BIAS_6) >> SHIFT_ONE);
            end
        end
    endfunction

    // Task to normalize the input number before the main algorithm.
    task do_normalization;
        inout [MANT_WIDTH-1:0] mantissa_to_normalize;
        inout [EXP_WIDTH-1:0]  exponent_to_normalize;
        inout                  normalization_flag;
        begin
            // This loop finds the most significant bit to normalize subnormal numbers.
            if (mantissa_to_normalize[MANT_IMPLICIT_POS]) begin
                reg is_exponent_even;
                is_exponent_even = (exponent_to_normalize[0] == BIT_ZERO);
                // If exponent is even, mantissa is effectively shifted left by 1
                // to make the exponent odd, which simplifies calculation.
                // sqrt(M*2^E) = sqrt(M/2 * 2^(E+1))
                if (is_exponent_even) begin
                    mantissa_to_normalize = mantissa_to_normalize << SHIFT_ONE;
                end
                exponent_to_normalize = adjust_exp_for_sqrt(exponent_to_normalize, is_exponent_even);
                normalization_flag = BIT_ONE;
            end else begin
                // Shift mantissa left until the implicit bit is 1 (for subnormals).
                mantissa_to_normalize = mantissa_to_normalize << SHIFT_ONE;
                exponent_to_normalize = exponent_to_normalize - EXP_ONE;
            end
        end
    endtask

    // Task to initialize iteration variables.
    task iter_init;
        inout [MANT_WIDTH-1:0] remainder;
        inout [MANT_WIDTH-1:0] result_so_far;
        inout [ITER_WIDTH-1:0] counter;
    begin
        remainder = MANT_ZERO_24;
        result_so_far = MANT_ZERO_24;
        counter = counter + ITER_ONE;
    end
    endtask

    // Task to finalize the result after iterations are complete.
    task iter_finalize;
        inout [IO_WIDTH-1:0]   final_result_reg;
        inout                  calculation_done_flag;
        input                  input_sign;
        input [EXP_WIDTH-1:0]  final_exponent;
        input [MANT_WIDTH-1:0] final_mantissa_result;
    begin
        final_result_reg[SIGN_IDX] = input_sign;
        final_result_reg[EXP_MSB_IDX:EXP_LSB_IDX] = final_exponent[EXP5_WIDTH-1:0];
        final_result_reg[MANT_MSB_IDX:0] = final_mantissa_result[9:0];
        calculation_done_flag = BIT_ONE;
    end
    endtask

    /**
     * @task iter_step
     * @brief Performs one step of the non-restoring square root algorithm.
     * This is a classic "digit-by-digit" algorithm adapted for binary.
     */
    task iter_step;
        inout [MANT_WIDTH-1:0] remainder;
        inout [MANT_WIDTH-1:0] result_so_far;
        inout [MANT_WIDTH-1:0] mantissa_in;
        inout [ITER_WIDTH-1:0] counter;
        inout [IO_WIDTH-1:0]   intermediate_result_reg;
        input                  input_sign;
        input [EXP_WIDTH-1:0]  current_exponent;
    begin
        reg [MANT_WIDTH-1:0] trial_subtractor;

        // Bring down the next two bits of the mantissa.
        remainder = (remainder << SHIFT_TWO) + mantissa_in[MANT_PAIR_MSB:MANT_PAIR_LSB];
        mantissa_in = mantissa_in << SHIFT_TWO;
        
        // Form the trial subtractor: (result_so_far << 2) + 1.
        trial_subtractor = (result_so_far << SHIFT_TWO) + MANT_ONE_24;

        if (remainder < trial_subtractor) begin
            // If remainder is smaller, the next bit of the result is 0.
            result_so_far = (result_so_far << SHIFT_ONE);
        end else begin
            // If remainder is larger or equal, the next bit is 1.
            result_so_far = (result_so_far << SHIFT_ONE) + MANT_ONE_24;
            remainder = remainder - trial_subtractor;
        end

        // Store intermediate result for debugging or pipelining.
        intermediate_result_reg[SIGN_IDX] = input_sign;
        intermediate_result_reg[EXP_MSB_IDX:EXP_LSB_IDX] = current_exponent[EXP5_WIDTH-1:0];
        intermediate_result_reg[MANT_MSB_IDX:0] = result_so_far[9:0];
        counter = counter + ITER_ONE;
    end
    endtask

    // Main task coordinating the iterative calculation.
    task do_iteration;
        inout [MANT_WIDTH-1:0] remainder;
        inout [MANT_WIDTH-1:0] result_so_far;
        inout [MANT_WIDTH-1:0] mantissa_in;
        inout [ITER_WIDTH-1:0] counter;
        inout [IO_WIDTH-1:0]   result_reg;
        inout                  calculation_done_flag;
        input                  input_sign;
        input [EXP_WIDTH-1:0]  current_exponent;
    begin
        if (counter == ITER_ZERO) begin
            iter_init(remainder, result_so_far, counter);
        end else if (counter <= ITER_FINAL_LIMIT) begin
            iter_step(remainder, result_so_far, mantissa_in, counter, result_reg, input_sign, current_exponent);
        end else begin
            iter_finalize(result_reg, calculation_done_flag, input_sign, current_exponent, result_so_far);
        end
    end
    endtask


    // Task to handle special input values like NaN, infinity, and negative numbers.
    task handle_special_cases;
        input is_nan_input;
        input is_negative_input;
        input [IO_WIDTH-1:0] original_input;
        output [IO_WIDTH-1:0] special_case_result;
        begin
            if (is_nan_input) begin
                // Sqrt of a NaN is a quieted version of that NaN.
                special_case_result = quietify_nan(original_input);
            end else if (is_negative_input) begin
                // Sqrt of a negative number is NaN.
                special_case_result = QUIET_NAN_CONST;
            end else begin
                // Covers +0, -0, and +Infinity.
                special_case_result = original_input;
            end
        end
    endtask

    // State flags
    reg        is_normal_number;
    reg        is_zero;
    reg        is_negative;
    reg        is_nan;
    reg        is_positive_infinity;

    // Registers for decomposed floating-point number
    reg                 sign;
    reg [EXP_WIDTH-1:0] exponent;
    reg [MANT_WIDTH-1:0] mantissa; // Extended precision mantissa

    // Control and state registers
    reg [CYCLE_WIDTH-1:0] cycle_counter;
    reg [ITER_WIDTH-1:0]  iteration_counter;
    reg                   calculation_finished;
    reg                   is_normalized;
    wire                  is_first_cycle;

    // Registers for the iterative algorithm
    reg [MANT_WIDTH-1:0] current_remainder;
    reg [MANT_WIDTH-1:0] current_sqrt_result;

    assign is_first_cycle = (cycle_counter == CYCLE_ZERO);

    // I/O registers
    reg [IO_WIDTH-1:0] input_register;
    reg [IO_WIDTH-1:0] result_register;

    // Module outputs
    assign IO_DATA  = result_register;
    assign IS_NINF  = BIT_ZERO; // Sqrt can't be negative infinity.
    assign IS_NAN   = is_nan && (cycle_counter > CYCLE_ZERO);
    assign IS_PINF  = is_positive_infinity && (cycle_counter > CYCLE_ZERO);
    assign RESULT   = ENABLE && ( (is_normal_number && calculation_finished) || (~is_normal_number && (cycle_counter > CYCLE_ZERO)) );

    // Latch input and decompose it when ENABLE is high.
    always @(posedge ENABLE) begin
        cycle_counter        = CYCLE_ZERO;
        iteration_counter    = ITER_ZERO;

        result_register      = HIGHZ_16; // Set output to high-Z initially.

        // Latch and decompose the input value from the IO bus.
        input_register = IO_DATA;
        sign           = IO_DATA[SIGN_IDX];
        exponent       = {BIT_ZERO, IO_DATA[EXP_MSB_IDX:EXP_LSB_IDX]}; // Pad to 6 bits.
        mantissa       = MANT_ZERO_24;
        mantissa[MANT_MSB_IDX:0]  = IO_DATA[MANT_MSB_IDX:0];

        // Detect special cases based on the input value.
        is_zero     = (IO_DATA[EXP_MSB_IDX:0] == ZERO_15);
        is_negative = (~is_zero) && (sign);
        is_nan  = is_nan_h(exponent[EXP5_WIDTH-1:0], mantissa[9:0]);
        is_positive_infinity = is_inf_h(exponent[EXP5_WIDTH-1:0], mantissa[9:0]) && (!sign);
        is_normal_number  = (!is_zero && !is_negative && !is_nan && !is_positive_infinity);

        // Pre-processing for the algorithm
        if (exponent != EXP_ZERO) begin
            // For normal numbers, add the implicit leading '1' to the mantissa.
            mantissa[MANT_IMPLICIT_POS] = BIT_ONE;
        end else begin
            // For subnormal numbers, adjust exponent to start normalization.
            exponent = exponent + EXP_ONE;
        end

        calculation_finished = BIT_ZERO;
        is_normalized        = BIT_ZERO;
    end

    // Main state machine, advances on each clock edge.
    always @(posedge CLK) begin
        if (!is_normal_number) begin
            // If it's a special case, the result is already determined. Do nothing.
        end else if (is_first_cycle) begin
            // First cycle is for setup, wait for the next cycle to start work.
        end else if (!is_normalized) begin
            // Normalize the number (primarily for subnormals).
            do_normalization(mantissa, exponent, is_normalized);
        end else begin
            // Perform the iterative square root calculation.
            do_iteration(current_remainder, current_sqrt_result, mantissa, iteration_counter, result_register, calculation_finished, sign, exponent);
        end

        // On the first cycle after ENABLE, handle special cases immediately.
        if (cycle_counter == CYCLE_ZERO) begin
            if (~is_normal_number) begin
                handle_special_cases(is_nan, is_negative, input_register, result_register);
            end
        end

        cycle_counter = cycle_counter + CYCLE_ONE;
    end

endmodule