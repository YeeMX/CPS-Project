#!/bin/bash
ssh -t pi@192.168.62.100 "sudo date -s @$(date +%s.%N)"
echo "虚拟机: $(date)"
echo "小车:   $(ssh pi@192.168.62.100 date)"
