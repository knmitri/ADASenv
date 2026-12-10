import { expect, test } from '@playwright/test';

test('launch a real episode, observe live motion, and reopen its recording', async ({page}) => {
  await page.goto('/');
  await page.getByLabel('Scenario', {exact:true}).selectOption('empty_perpendicular');
  await page.getByLabel('ADAS stack').selectOption('hybrid_astar');
  await page.getByLabel('Live pacing').selectOption('8');
  await expect(page.locator('.canvas canvas')).toBeVisible();
  await page.getByRole('button',{name:'Launch simulation'}).click();
  await expect(page.getByTestId('tick')).toHaveText(/TICK [1-9]\d*\s*\//,{timeout:12_000});
  await expect(page.getByTestId('speed')).not.toHaveText('0.00 m/s',{timeout:10_000});
  const status = page.locator('.status');
  await expect(status).toHaveText(/COMPLETED/, {timeout:45_000});
  const id = (await status.innerText()).split(' · ')[1];
  await page.getByRole('button',{name:'Run Explorer'}).click();
  await page.getByRole('button',{name:new RegExp(`Open run ${id}`)}).click();
  await expect(page.getByTestId('tick')).toHaveText(/TICK 0 \/ [1-9]/);
  await page.getByRole('button',{name:'Next step'}).click();
  await expect(page.getByTestId('tick')).toHaveText(/TICK 1 \//);
  await page.getByRole('button',{name:'Show telemetry charts'}).click();
  await expect(page.getByLabel('Plot against simulation time').locator('canvas').first()).toBeVisible();
});