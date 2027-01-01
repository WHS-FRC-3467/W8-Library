/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.lib.physics;

import java.awt.image.BufferedImage;
import java.awt.image.IndexColorModel;
import java.awt.image.WritableRaster;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import javax.imageio.IIOImage;
import javax.imageio.ImageIO;
import javax.imageio.ImageTypeSpecifier;
import javax.imageio.ImageWriter;
import javax.imageio.metadata.IIOMetadata;
import javax.imageio.metadata.IIOMetadataNode;
import javax.imageio.stream.ImageOutputStream;

/**
 * Writes an animated GIF.
 *
 * <p>A GIF can only have 256 different colors. They are chosen from several pictures spread over the
 * whole film. Choosing them from one picture would leave out anything that isn't in it.
 */
final class GifWriter implements AutoCloseable {
    private static final int TRANSPARENT = 255; // The last color number means "same as the picture before"
    // Colors this close (sum of red, green and blue) count as the same. The renderer adds noise, and
    // redrawing it would make the file several times bigger
    private static final int SAME_COLOR = 9;
    private static final String METADATA_FORMAT = "javax_imageio_gif_image_1.0";

    private final int width;
    private final int height;
    private final int[] palette;
    private final IndexColorModel colorModel;
    private final byte[] nearest = new byte[1 << 18]; // Palette numbers of colors, looked up once each
    private final boolean[] known = new boolean[1 << 18];

    private final ImageWriter writer;
    private final ImageOutputStream file;
    private int[] shown = null; // The colors that viewers currently see, before reducing them

    /**
     * Starts a file.
     *
     * @param path the file to write, replacing it if it exists
     * @param width width in pixels
     * @param height height in pixels
     * @param examples pictures to choose colors from, as 0xRRGGBB pixels
     */
    GifWriter(File path, int width, int height, List<int[]> examples) throws IOException {
        this.width = width;
        this.height = height;
        palette = choosePalette(examples);
        byte[][] channels = new byte[3][TRANSPARENT + 1];
        for (int i = 0; i < palette.length; i++) {
            channels[0][i] = (byte) (palette[i] >> 16);
            channels[1][i] = (byte) (palette[i] >> 8);
            channels[2][i] = (byte) palette[i];
        }
        colorModel = new IndexColorModel(8, TRANSPARENT + 1, channels[0], channels[1], channels[2], TRANSPARENT);

        if (path.exists() && !path.delete()) { // The stream would leave the end of a longer old file
            throw new IOException("Can't replace " + path + ". Is it open in another program?");
        }
        writer = ImageIO.getImageWritersByFormatName("gif").next();
        file = ImageIO.createImageOutputStream(path);
        writer.setOutput(file);
        writer.prepareWriteSequence(null);
    }

    /**
     * Adds a picture.
     *
     * @param colors the pixels, row by row from the top left, as 0xRRGGBB
     * @param hundredths how long to show it, in hundredths of a second, the only unit GIF has
     */
    void add(int[] colors, int hundredths) throws IOException {
        boolean first = shown == null;
        if (first) {
            shown = colors.clone();
        }
        byte[] numbers = new byte[colors.length];
        for (int i = 0; i < colors.length; i++) {
            if (!first && difference(colors[i], shown[i]) <= SAME_COLOR) {
                numbers[i] = (byte) TRANSPARENT;
            } else {
                numbers[i] = nearest(colors[i]);
                shown[i] = colors[i];
            }
        }
        WritableRaster raster = colorModel.createCompatibleWritableRaster(width, height);
        raster.setDataElements(0, 0, width, height, numbers);
        BufferedImage image = new BufferedImage(colorModel, raster, false, null);

        IIOMetadata metadata = writer.getDefaultImageMetadata(new ImageTypeSpecifier(image), null);
        IIOMetadataNode root = (IIOMetadataNode) metadata.getAsTree(METADATA_FORMAT);
        IIOMetadataNode control = child(root, "GraphicControlExtension");
        control.setAttribute("disposalMethod", "doNotDispose"); // The next picture is drawn on top
        control.setAttribute("userInputFlag", "FALSE");
        control.setAttribute("transparentColorFlag", "TRUE");
        control.setAttribute("transparentColorIndex", Integer.toString(TRANSPARENT));
        control.setAttribute("delayTime", Integer.toString(hundredths));
        if (first) {
            // Without this, a GIF plays only once
            IIOMetadataNode loop = new IIOMetadataNode("ApplicationExtension");
            loop.setAttribute("applicationID", "NETSCAPE");
            loop.setAttribute("authenticationCode", "2.0");
            loop.setUserObject(new byte[] {1, 0, 0}); // 0: loop forever
            child(root, "ApplicationExtensions").appendChild(loop);
        }
        metadata.setFromTree(METADATA_FORMAT, root);
        writer.writeToSequence(new IIOImage(image, null, metadata), null);
    }

    @Override
    public void close() throws IOException {
        writer.endWriteSequence();
        file.close();
        writer.dispose();
    }

    private static IIOMetadataNode child(IIOMetadataNode parent, String name) {
        for (int i = 0; i < parent.getLength(); i++) {
            if (parent.item(i).getNodeName().equals(name)) {
                return (IIOMetadataNode) parent.item(i);
            }
        }
        IIOMetadataNode node = new IIOMetadataNode(name);
        parent.appendChild(node);
        return node;
    }

    private static int channel(int color, int channel) {
        return color >> (16 - 8 * channel) & 255;
    }

    private static int difference(int a, int b) {
        int sum = 0;
        for (int c = 0; c < 3; c++) {
            sum += Math.abs(channel(a, c) - channel(b, c));
        }
        return sum;
    }

    /** Finds the palette color that is closest to a color, rounded to 6 bits per channel. */
    private byte nearest(int color) {
        int key = (color >> 18 & 63) << 12 | (color >> 10 & 63) << 6 | (color >> 2 & 63);
        if (!known[key]) {
            int best = 0;
            int bestDistance = Integer.MAX_VALUE;
            for (int i = 0; i < palette.length; i++) {
                int distance = 0;
                for (int c = 0; c < 3; c++) {
                    int d = channel(color, c) - channel(palette[i], c);
                    distance += d * d;
                }
                if (distance < bestDistance) {
                    best = i;
                    bestDistance = distance;
                }
            }
            nearest[key] = (byte) best;
            known[key] = true;
        }
        return nearest[key];
    }

    /** A color that occurs in the examples, and how much it matters. */
    private record Swatch(double[] color, double weight) {}

    /** Some similar colors that will share one place in the palette. */
    private static final class Group {
        final List<Swatch> swatches;
        final double[] mean = new double[3];
        int widestChannel = 0;
        double spread = 0.0; // Weighted squared distance from the mean in the widest channel

        Group(List<Swatch> swatches) {
            this.swatches = swatches;
            double total = swatches.stream().mapToDouble(Swatch::weight).sum();
            for (int c = 0; c < 3; c++) {
                double sum = 0.0;
                for (Swatch swatch : swatches) {
                    sum += swatch.weight * swatch.color[c];
                }
                mean[c] = sum / total;
                double channelSpread = 0.0;
                for (Swatch swatch : swatches) {
                    double d = swatch.color[c] - mean[c];
                    channelSpread += swatch.weight * d * d;
                }
                if (channelSpread > spread) {
                    spread = channelSpread;
                    widestChannel = c;
                }
            }
        }
    }

    /** Starts with one group of all colors, and keeps splitting the group that varies the most. */
    private static int[] choosePalette(List<int[]> examples) {
        // Average together colors that agree in their first 5 bits
        double[][] sums = new double[1 << 15][4];
        for (int[] example : examples) {
            for (int color : example) {
                double[] sum = sums[(color >> 19 & 31) << 10 | (color >> 11 & 31) << 5 | (color >> 3 & 31)];
                for (int c = 0; c < 3; c++) {
                    sum[c] += channel(color, c);
                }
                sum[3]++;
            }
        }
        List<Swatch> all = new ArrayList<>();
        for (double[] sum : sums) {
            if (sum[3] > 0.0) {
                // The square root keeps the carpet from using up the palette, so small things such
                // as fuel keep their real colors
                all.add(new Swatch(
                        new double[] {sum[0] / sum[3], sum[1] / sum[3], sum[2] / sum[3]}, Math.sqrt(sum[3])));
            }
        }

        List<Group> groups = new ArrayList<>(List.of(new Group(all)));
        while (groups.size() < TRANSPARENT) {
            Group widest = groups.get(0);
            for (Group group : groups) {
                widest = group.spread > widest.spread ? group : widest;
            }
            if (widest.spread < 1e-6) {
                break; // Every color has its own place already
            }
            int c = widest.widestChannel;
            double middle = widest.mean[c];
            groups.remove(widest);
            groups.add(new Group(
                    widest.swatches.stream().filter(s -> s.color[c] <= middle).toList()));
            groups.add(new Group(
                    widest.swatches.stream().filter(s -> s.color[c] > middle).toList()));
        }
        int[] palette = new int[groups.size()];
        Arrays.setAll(palette, i -> {
            double[] mean = groups.get(i).mean;
            return (int) Math.round(mean[0]) << 16 | (int) Math.round(mean[1]) << 8 | (int) Math.round(mean[2]);
        });
        return palette;
    }
}
