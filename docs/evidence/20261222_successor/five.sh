# five.sh <prefix>: the five failed field handovers, one after another
C=outputs/field-candidate/operator.json
for x in "a 283eec17 1" "b 5e995a7b 1" "c 8f7ee05c 1" "d 9ac6b409 0" "e acd62d30 2,1"; do set -- $x "$P"
 bash /tmp/eco65_pair.sh $P-$1 $2 $3 $C 20 > /tmp/pair-$P-$1.txt 2>&1
 echo "$P-$1: $(grep -aoE '"elapsed_s": [0-9.]+|"route_if_ready": "[A-Z]+"|"saving_s": [-0-9.]+|STOPPED.*|(PlanningBudgetExhausted|ValueError|Error): .{0,260}' /tmp/pair-$P-$1.txt | tr '\n' ' ')"
done
