`include "sqrt2.sv"

module sqrt2_tb;
    localparam CLOCK_PERIOD_UNITS = 2;
    localparam MAX_ERRORS         = 20;
    localparam TIMEOUT_CYCLES     = 1000;
    localparam LOG_ONLY_ERRORS = 1; 

    reg         clk;
    reg         enable;
    wire        IS_NAN, IS_PINF, IS_NINF, RESULT;

    reg  [15:0] io_data_reg;
    wire [15:0] io_data_wire;
    assign io_data_wire = io_data_reg;

    integer test_count, error_count, input_file_descriptor, timeout_counter;
    integer file_pos, eof_reached, timed_out;
    integer max_tests;

    string file_name = "test.txt";
    // string file_name = "tests_only_special_values.txt";
    // string file_name = "tests_full.txt";
    
    reg [15:0]  input_data, expected_result;
    reg [127:0] file_line;

    sqrt2 dut (
        .IO_DATA(io_data_wire),
        .CLK(clk),
        .ENABLE(enable),
        .IS_NAN(IS_NAN),
        .IS_NINF(IS_NINF),
        .IS_PINF(IS_PINF),
        .RESULT(RESULT)
    );

    initial begin
        clk = 1'b0;
        forever #(CLOCK_PERIOD_UNITS/2) clk = ~clk;
    end

    task automatic reset_io_bus();
        begin
            io_data_reg = 16'hzzzz;
            enable = 1'b0;
        end
    endtask

    task automatic apply_test_input(input [15:0] value);
        begin
            @(posedge clk);
            io_data_reg = value;
            enable = 1'b1;
            @(posedge clk);
            reset_io_bus();
        end
    endtask

    task automatic wait_for_result(output integer timed_out);
        begin
            timed_out = 0;
            timeout_counter = 0;
            while (~RESULT && timeout_counter < TIMEOUT_CYCLES) begin
                @(posedge clk);
                timeout_counter++;
            end
            if (timeout_counter >= TIMEOUT_CYCLES)
                timed_out = 1;
        end
    endtask

    

    task automatic log_result(input [15:0] expected, input [15:0] actual);
        string status;
        begin
            if (expected !== actual) begin
                error_count++;
                status = "ERROR";
            end else begin
                status = "OK";
            end

            if (!LOG_ONLY_ERRORS || status == "ERROR") begin
                $display("| %4d | %04h | %04h | %04h |   %b   |   %b   |   %b   | %5s |",
                        test_count, input_data, expected, actual,
                        IS_NAN, IS_PINF, IS_NINF, status);
            end
        end
    endtask

    initial begin
        $display("===========================================================================");
        $display("  sqrt2 Testbench Simulation (pretty log, aligned table)");
        $display("===========================================================================");

        reset_io_bus();
        test_count   = 0;
        error_count  = 0;

        input_file_descriptor = $fopen(file_name, "r");
        if (input_file_descriptor == 0) begin
            $fatal(2, "ERROR: Cannot open test file.");
        end
        max_tests = 0;
        while ($fgets(file_line, input_file_descriptor)) begin
            if ($sscanf(file_line, "%h %h", input_data, expected_result) == 2)
                max_tests++;
        end
        $fclose(input_file_descriptor);

        $display("  Test file contains %0d tests.", max_tests);

        input_file_descriptor = $fopen(file_name, "r");

        $display("---------------------------------------------------------------------------");
        $display("  %-6s %3s   %-4s %-6s %-7s %-7s %-7s %-6s",
                 "Test", "Input", "Ans", "Actual", "IS_NAN", "IS_PINF", "IS_NINF", "Status");
        $display("---------------------------------------------------------------------------");

        eof_reached = 0;

        while (!eof_reached && test_count < max_tests && error_count < MAX_ERRORS) begin
            file_pos = $fgets(file_line, input_file_descriptor);
            if (file_pos == 0) begin
                eof_reached = 1;
            end else if ($sscanf(file_line, "%h %h", input_data, expected_result) == 2) begin
                apply_test_input(input_data);
                wait_for_result(timed_out);
                test_count++;
                log_result(expected_result, io_data_wire);
                @(posedge clk);
            end
        end

        $display("---------------------------------------------------------------------------");
        $display("Summary:");
        $display("  Total tests attempted: %0d", test_count);

        if (error_count == 0) begin
            if (test_count > 0)
                $display("  Result: PASSED (%0d tests).", test_count);
            else
                $display("  Result: UNKNOWN (no tests executed).");
        end else begin
            $display("  Result: FAILED (%0d errors in %0d tests).", error_count, test_count);
        end
        $display("===========================================================================");

        $fclose(input_file_descriptor);
        $finish;
    end
endmodule
