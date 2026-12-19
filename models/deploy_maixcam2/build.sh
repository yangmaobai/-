set -e
cd /data
pulsar2 build --target_hardware AX620E --input ./export.onnx --output_dir ./tmp_npu --config ./config/npu.json
cp tmp_npu/compiled.axmodel out/shape_seg_npu.axmodel
pulsar2 build --target_hardware AX620E --input ./export.onnx --output_dir ./tmp_vnpu --config ./config/vnpu.json
cp tmp_vnpu/compiled.axmodel out/shape_seg_vnpu.axmodel
