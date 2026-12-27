# Dual-arm snapshot example

[Download the offline example](https://github.com/sige0002/bagframe/raw/main/docs/dual/snapshots.zip). Extract the files, then open `index.html` in a browser. Both `.mcap` files contain the selected messages. The PNG in this directory is a browser screenshot of the first result.

The images, message payloads and recorded timestamps in the screenshot and example come from [IO-AI's T-shirt folding DualArxR5a sample by io-intelligence](https://huggingface.co/datasets/io-intelligence/FoldingTShirt_DualArxR5a_Samples/tree/8b69c5b0fea2f6d923380416244dd47709ff3430), under the [Apache License 2.0](LICENSE). We selected two snapshots from `livingroom_T-shirt_folding_DualArxR5a_251110_173213_0.mcap`, copied selected messages into new MCAP files, extracted the JPEGs, and added the report, manifest and screenshot. There are no additional sensor readings between the two snapshots.

To regenerate, follow [the benchmark download instructions](https://github.com/sige0002/bagframe/blob/main/bench/snapshots.md) and run

```sh
bagframe dual.mcap --anchor io_teleop/joint_cmd --frame 2100 --frame 3500 \
  --keep-type sensor_msgs/CompressedImage --keep io_teleop/joint_states \
  --past --within 100ms --sync-within 40ms --preview --out-dir demo
```

The demo is for offline inspection. Do not publish its recorded commands to a robot.
